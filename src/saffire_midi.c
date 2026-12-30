/*
 * Focusrite Saffire 6 USB (1.1) — Native macOS CoreMIDI <-> USB Interface 1 Bridge
 *
 * Verified hardware descriptors on Interface 1:
 *  - Pipe 1: EP 0x03 (Interrupt OUT, maxPacket=8 B, interval=1 ms) — raw MIDI TX
 *  - Pipe 2: EP 0x84 (Interrupt IN,  maxPacket=16 B, interval=1 ms) — raw MIDI RX
 *
 * Exposes virtual CoreMIDI ports "Focusrite Saffire 6 USB MIDI" so Logic Pro,
 * Ableton Live, GarageBand, Reaper, MainStage, etc. can use the rear 5-pin DIN
 * MIDI IN and MIDI OUT jacks natively, with automatic USB hot-plug reconnect.
 */

#include "saffire_midi.h"
#include "saffire_usb.h"

#include <CoreFoundation/CoreFoundation.h>
#include <CoreMIDI/CoreMIDI.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/usb/IOUSBLib.h>
#include <mach/mach_time.h>

#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#define MIDI_IN_BUF_SIZE  16
#define MIDI_OUT_MAX_PKT  8

struct SaffireMIDIBridge {
    MIDIClientRef                midi_client;
    MIDIEndpointRef              midi_source; /* Hardware MIDI IN -> macOS apps */
    MIDIEndpointRef              midi_dest;   /* macOS apps -> Hardware MIDI OUT */

    IOUSBDeviceInterface320    **usb_dev;
    IOUSBInterfaceInterface300 **usb_intf;
    CFRunLoopSourceRef           async_source;
    uint8_t                      out_pipe_ref;
    uint8_t                      in_pipe_ref;
    uint16_t                     out_max_pkt;
    uint16_t                     in_max_pkt;
    uint8_t                      in_buf[MIDI_IN_BUF_SIZE];

    /* Running-status raw MIDI byte parser for hardware MIDI IN */
    uint8_t                      running_status;
    uint8_t                      msg_buf[3];
    uint8_t                      msg_pos;
    uint8_t                      msg_expected;
    bool                         in_sysex;
    uint8_t                      sysex_buf[256];
    uint16_t                     sysex_len;

    IONotificationPortRef        notify_port;
    io_iterator_t                match_iter;
    io_iterator_t                term_iter;

    pthread_t                    thread;
    CFRunLoopRef                 runloop;
    pthread_mutex_t              usb_mutex;
    pthread_mutex_t              rl_mutex;
    pthread_cond_t               rl_cond;
    bool                         rl_ready;

    _Atomic bool                 running;
    _Atomic bool                 connected;
    _Atomic uint64_t             rx_bytes;
    _Atomic uint64_t             tx_bytes;
    _Atomic uint64_t             rx_messages;
    _Atomic uint64_t             tx_messages;
};

/* ---------------- Raw MIDI Byte Stream -> CoreMIDI ---------------- */

static uint8_t midi_expected_data_bytes(uint8_t status) {
    switch (status & 0xF0) {
        case 0x80: /* Note Off */
        case 0x90: /* Note On */
        case 0xA0: /* Poly Pressure */
        case 0xB0: /* Control Change */
        case 0xE0: /* Pitch Bend */
            return 2;
        case 0xC0: /* Program Change */
        case 0xD0: /* Channel Pressure */
            return 1;
        default:
            break;
    }
    switch (status) {
        case 0xF1: /* MTC Quarter Frame */
        case 0xF3: /* Song Select */
            return 1;
        case 0xF2: /* Song Position Pointer */
            return 2;
        default:
            return 0;
    }
}

static void emit_midi_bytes(SaffireMIDIBridge *b, const uint8_t *bytes, uint16_t len) {
    if (!b->midi_source || len == 0) return;

    Byte pkt_storage[512];
    MIDIPacketList *pkt_list = (MIDIPacketList *)pkt_storage;
    MIDIPacket *pkt = MIDIPacketListInit(pkt_list);
    pkt = MIDIPacketListAdd(pkt_list, sizeof(pkt_storage), pkt, mach_absolute_time(), len, bytes);
    if (pkt) {
        MIDIReceived(b->midi_source, pkt_list);
        atomic_fetch_add_explicit(&b->rx_messages, 1, memory_order_relaxed);
    }
}

static void feed_raw_midi_byte(SaffireMIDIBridge *b, uint8_t byte) {
    /* System Real-Time (0xF8..0xFF) can appear anywhere without disturbing running status */
    if (byte >= 0xF8) {
        emit_midi_bytes(b, &byte, 1);
        return;
    }

    if (byte == 0xF0) {
        /* Start SysEx */
        b->in_sysex = true;
        b->sysex_len = 0;
        b->sysex_buf[b->sysex_len++] = 0xF0;
        b->running_status = 0;
        return;
    }

    if (byte == 0xF7) {
        /* End SysEx */
        if (b->in_sysex) {
            if (b->sysex_len < sizeof(b->sysex_buf)) {
                b->sysex_buf[b->sysex_len++] = 0xF7;
            }
            emit_midi_bytes(b, b->sysex_buf, b->sysex_len);
            b->in_sysex = false;
            b->sysex_len = 0;
        }
        return;
    }

    if (byte & 0x80) {
        /* New status byte */
        b->in_sysex = false;
        b->sysex_len = 0;
        uint8_t data_len = midi_expected_data_bytes(byte);
        if (data_len == 0) {
            /* Single-byte system common (e.g. Tune Request 0xF6) */
            emit_midi_bytes(b, &byte, 1);
            if (byte >= 0xF0) b->running_status = 0;
            return;
        }
        b->running_status = (byte < 0xF0) ? byte : 0;
        b->msg_buf[0] = byte;
        b->msg_pos = 1;
        b->msg_expected = (uint8_t)(1 + data_len);
        return;
    }

    /* Data byte (0x00..0x7F) */
    if (b->in_sysex) {
        if (b->sysex_len < sizeof(b->sysex_buf) - 1) {
            b->sysex_buf[b->sysex_len++] = byte;
        }
        return;
    }

    if (b->msg_pos == 0) {
        if (b->running_status == 0) return;
        uint8_t data_len = midi_expected_data_bytes(b->running_status);
        b->msg_buf[0] = b->running_status;
        b->msg_pos = 1;
        b->msg_expected = (uint8_t)(1 + data_len);
    }

    b->msg_buf[b->msg_pos++] = byte;
    if (b->msg_pos >= b->msg_expected) {
        emit_midi_bytes(b, b->msg_buf, b->msg_expected);
        b->msg_pos = 0;
    }
}

/* ---------------- CoreMIDI Destination -> Hardware MIDI OUT ---------------- */

static void midi_read_proc(const MIDIPacketList *pktlist, void *readProcRefCon, void *srcConnRefCon) {
    (void)srcConnRefCon;
    SaffireMIDIBridge *b = (SaffireMIDIBridge *)readProcRefCon;
    if (!b || !atomic_load_explicit(&b->connected, memory_order_acquire)) {
        return;
    }

    pthread_mutex_lock(&b->usb_mutex);
    if (b->usb_intf && b->out_pipe_ref != 0) {
        const MIDIPacket *pkt = &pktlist->packet[0];
        for (UInt32 i = 0; i < pktlist->numPackets; i++) {
            uint32_t offset = 0;
            while (offset < pkt->length) {
                uint32_t chunk = pkt->length - offset;
                if (chunk > b->out_max_pkt) chunk = b->out_max_pkt;
                uint8_t tx[MIDI_OUT_MAX_PKT];
                memcpy(tx, pkt->data + offset, chunk);
                IOReturn r = (*b->usb_intf)->WritePipe(b->usb_intf, b->out_pipe_ref, tx, chunk);
                if (r == kIOReturnSuccess) {
                    atomic_fetch_add_explicit(&b->tx_bytes, chunk, memory_order_relaxed);
                } else {
                    break;
                }
                offset += chunk;
            }
            atomic_fetch_add_explicit(&b->tx_messages, 1, memory_order_relaxed);
            pkt = MIDIPacketNext(pkt);
        }
    }
    pthread_mutex_unlock(&b->usb_mutex);
}

/* ---------------- USB Interface 1 Async Interrupt IN ---------------- */

static void submit_midi_in_read(SaffireMIDIBridge *b);

static void midi_in_callback(void *refcon, IOReturn result, void *arg0) {
    SaffireMIDIBridge *b = (SaffireMIDIBridge *)refcon;
    uintptr_t bytes_read = (uintptr_t)arg0;

    if ((result == kIOReturnSuccess || result == kIOReturnUnderrun) && bytes_read > 0) {
        if (bytes_read > MIDI_IN_BUF_SIZE) bytes_read = MIDI_IN_BUF_SIZE;
        atomic_fetch_add_explicit(&b->rx_bytes, bytes_read, memory_order_relaxed);
        for (uintptr_t i = 0; i < bytes_read; i++) {
            feed_raw_midi_byte(b, b->in_buf[i]);
        }
    } else if (result != kIOReturnAborted) {
        /* Device likely detached or stalled */
        return;
    }

    if (atomic_load_explicit(&b->running, memory_order_acquire) &&
        atomic_load_explicit(&b->connected, memory_order_acquire)) {
        submit_midi_in_read(b);
    }
}

static void submit_midi_in_read(SaffireMIDIBridge *b) {
    if (!b->usb_intf || b->in_pipe_ref == 0) return;
    UInt32 req_size = b->in_max_pkt;
    if (req_size > MIDI_IN_BUF_SIZE) req_size = MIDI_IN_BUF_SIZE;
    (*b->usb_intf)->ReadPipeAsync(b->usb_intf, b->in_pipe_ref, b->in_buf, req_size, midi_in_callback, b);
}

/* ---------------- USB Interface 1 Open / Close & Hot-Plug ---------------- */

static void close_usb_midi(SaffireMIDIBridge *b) {
    atomic_store_explicit(&b->connected, false, memory_order_release);

    pthread_mutex_lock(&b->usb_mutex);
    if (b->usb_intf) {
        if (b->in_pipe_ref)  (*b->usb_intf)->AbortPipe(b->usb_intf, b->in_pipe_ref);
        if (b->out_pipe_ref) (*b->usb_intf)->AbortPipe(b->usb_intf, b->out_pipe_ref);
    }
    if (b->async_source && b->runloop) {
        CFRunLoopRemoveSource(b->runloop, b->async_source, kCFRunLoopDefaultMode);
        CFRelease(b->async_source);
        b->async_source = NULL;
    }
    if (b->usb_intf) {
        (*b->usb_intf)->USBInterfaceClose(b->usb_intf);
        (*b->usb_intf)->Release(b->usb_intf);
        b->usb_intf = NULL;
    }
    if (b->usb_dev) {
        (*b->usb_dev)->Release(b->usb_dev);
        b->usb_dev = NULL;
    }
    b->in_pipe_ref = 0;
    b->out_pipe_ref = 0;
    pthread_mutex_unlock(&b->usb_mutex);
}

static void open_usb_midi_from_service(SaffireMIDIBridge *b, io_service_t svc) {
    if (atomic_load_explicit(&b->connected, memory_order_acquire)) {
        return;
    }

    IOCFPlugInInterface **plug = NULL;
    SInt32 score = 0;
    if (IOCreatePlugInInterfaceForService(svc, kIOUSBDeviceUserClientTypeID, kIOCFPlugInInterfaceID, &plug, &score) != kIOReturnSuccess || !plug) {
        return;
    }

    IOUSBDeviceInterface320 **usb_dev = NULL;
    HRESULT hr = (*plug)->QueryInterface(plug, CFUUIDGetUUIDBytes(kIOUSBDeviceInterfaceID320), (LPVOID *)&usb_dev);
    (*plug)->Release(plug);
    if (hr != 0 || !usb_dev) {
        return;
    }

    IOUSBFindInterfaceRequest req = {
        kIOUSBFindInterfaceDontCare, kIOUSBFindInterfaceDontCare,
        kIOUSBFindInterfaceDontCare, kIOUSBFindInterfaceDontCare
    };
    io_iterator_t iter = IO_OBJECT_NULL;
    if ((*usb_dev)->CreateInterfaceIterator(usb_dev, &req, &iter) != kIOReturnSuccess || !iter) {
        (*usb_dev)->Release(usb_dev);
        return;
    }

    IOUSBInterfaceInterface300 **midi_intf = NULL;
    io_service_t isvc;
    while ((isvc = IOIteratorNext(iter)) != IO_OBJECT_NULL) {
        IOCFPlugInInterface **iplug = NULL;
        if (IOCreatePlugInInterfaceForService(isvc, kIOUSBInterfaceUserClientTypeID, kIOCFPlugInInterfaceID, &iplug, &score) == kIOReturnSuccess && iplug) {
            IOUSBInterfaceInterface300 **intf = NULL;
            if ((*iplug)->QueryInterface(iplug, CFUUIDGetUUIDBytes(kIOUSBInterfaceInterfaceID300), (LPVOID *)&intf) == 0 && intf) {
                UInt8 inum = 0xFF;
                (*intf)->GetInterfaceNumber(intf, &inum);
                if (inum == SAFFIRE6_MIDI_INTERFACE) {
                    midi_intf = intf;
                    (*iplug)->Release(iplug);
                    IOObjectRelease(isvc);
                    break;
                }
                (*intf)->Release(intf);
            }
            (*iplug)->Release(iplug);
        }
        IOObjectRelease(isvc);
    }
    IOObjectRelease(iter);

    if (!midi_intf) {
        (*usb_dev)->Release(usb_dev);
        return;
    }

    if ((*midi_intf)->USBInterfaceOpen(midi_intf) != kIOReturnSuccess) {
        (*midi_intf)->Release(midi_intf);
        (*usb_dev)->Release(usb_dev);
        return;
    }

    UInt8 num_eps = 0;
    (*midi_intf)->GetNumEndpoints(midi_intf, &num_eps);
    uint8_t out_pipe = 0, in_pipe = 0;
    uint16_t out_max = MIDI_OUT_MAX_PKT, in_max = MIDI_IN_BUF_SIZE;

    for (UInt8 p = 1; p <= num_eps; p++) {
        UInt8 dir = 0, num = 0, type = 0, interval = 0;
        UInt16 max_pkt = 0;
        if ((*midi_intf)->GetPipeProperties(midi_intf, p, &dir, &num, &type, &max_pkt, &interval) == kIOReturnSuccess) {
            if (type == kUSBInterrupt && dir == kUSBOut && out_pipe == 0) {
                out_pipe = p;
                out_max = max_pkt;
            } else if (type == kUSBInterrupt && dir == kUSBIn && in_pipe == 0) {
                in_pipe = p;
                in_max = max_pkt;
            }
        }
    }

    CFRunLoopSourceRef src = NULL;
    if (out_pipe == 0 || in_pipe == 0 ||
        (*midi_intf)->CreateInterfaceAsyncEventSource(midi_intf, &src) != kIOReturnSuccess || !src) {
        (*midi_intf)->USBInterfaceClose(midi_intf);
        (*midi_intf)->Release(midi_intf);
        (*usb_dev)->Release(usb_dev);
        return;
    }

    pthread_mutex_lock(&b->usb_mutex);
    b->usb_dev      = usb_dev;
    b->usb_intf     = midi_intf;
    b->async_source = src;
    b->out_pipe_ref = out_pipe;
    b->in_pipe_ref  = in_pipe;
    b->out_max_pkt  = out_max;
    b->in_max_pkt   = in_max;
    b->running_status = 0;
    b->msg_pos = 0;
    b->in_sysex = false;
    CFRunLoopAddSource(b->runloop, src, kCFRunLoopDefaultMode);
    atomic_store_explicit(&b->connected, true, memory_order_release);
    pthread_mutex_unlock(&b->usb_mutex);

    submit_midi_in_read(b);
}

static void on_usb_matched(void *refcon, io_iterator_t iter) {
    SaffireMIDIBridge *b = (SaffireMIDIBridge *)refcon;
    io_service_t svc;
    while ((svc = IOIteratorNext(iter)) != IO_OBJECT_NULL) {
        open_usb_midi_from_service(b, svc);
        IOObjectRelease(svc);
    }
}

static void on_usb_terminated(void *refcon, io_iterator_t iter) {
    SaffireMIDIBridge *b = (SaffireMIDIBridge *)refcon;
    bool saw_any = false;
    io_service_t svc;
    while ((svc = IOIteratorNext(iter)) != IO_OBJECT_NULL) {
        saw_any = true;
        IOObjectRelease(svc);
    }
    if (saw_any) {
        close_usb_midi(b);
    }
}

static CFMutableDictionaryRef make_saffire_matching_dict(void) {
    CFMutableDictionaryRef matching = IOServiceMatching(kIOUSBDeviceClassName);
    if (!matching) return NULL;
    SInt32 vid = SAFFIRE6_VID, pid = SAFFIRE6_PID_USB11;
    CFNumberRef v = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &vid);
    CFNumberRef p = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &pid);
    CFDictionarySetValue(matching, CFSTR(kUSBVendorID), v);
    CFDictionarySetValue(matching, CFSTR(kUSBProductID), p);
    CFRelease(v);
    CFRelease(p);
    return matching;
}

static void *midi_thread_main(void *arg) {
    SaffireMIDIBridge *b = (SaffireMIDIBridge *)arg;
    CFRunLoopRef rl = CFRunLoopGetCurrent();

    pthread_mutex_lock(&b->rl_mutex);
    b->runloop = rl;
    b->rl_ready = true;
    pthread_cond_signal(&b->rl_cond);
    pthread_mutex_unlock(&b->rl_mutex);

    b->notify_port = IONotificationPortCreate(kIOMainPortDefault);
    if (b->notify_port) {
        CFRunLoopSourceRef nsrc = IONotificationPortGetRunLoopSource(b->notify_port);
        CFRunLoopAddSource(rl, nsrc, kCFRunLoopDefaultMode);

        CFMutableDictionaryRef match1 = make_saffire_matching_dict();
        CFMutableDictionaryRef match2 = make_saffire_matching_dict();
        if (match1 && IOServiceAddMatchingNotification(b->notify_port, kIOMatchedNotification,
                                                       match1, on_usb_matched, b, &b->match_iter) == kIOReturnSuccess) {
            on_usb_matched(b, b->match_iter);
        }
        if (match2 && IOServiceAddMatchingNotification(b->notify_port, kIOTerminatedNotification,
                                                       match2, on_usb_terminated, b, &b->term_iter) == kIOReturnSuccess) {
            /* Arm termination iterator */
            io_service_t dummy;
            while ((dummy = IOIteratorNext(b->term_iter)) != IO_OBJECT_NULL) IOObjectRelease(dummy);
        }
    }

    CFRunLoopRun();

    close_usb_midi(b);
    if (b->match_iter)  { IOObjectRelease(b->match_iter); b->match_iter = IO_OBJECT_NULL; }
    if (b->term_iter)   { IOObjectRelease(b->term_iter);  b->term_iter  = IO_OBJECT_NULL; }
    if (b->notify_port) { IONotificationPortDestroy(b->notify_port); b->notify_port = NULL; }
    return NULL;
}

/* ---------------- Public API ---------------- */

SaffireMIDIBridge *saffire_midi_start(void) {
    SaffireMIDIBridge *b = (SaffireMIDIBridge *)calloc(1, sizeof(SaffireMIDIBridge));
    if (!b) return NULL;

    pthread_mutex_init(&b->usb_mutex, NULL);
    pthread_mutex_init(&b->rl_mutex, NULL);
    pthread_cond_init(&b->rl_cond, NULL);
    atomic_init(&b->running, true);
    atomic_init(&b->connected, false);

    OSStatus st = MIDIClientCreate(CFSTR("Focusrite Saffire 6 USB MIDI"), NULL, NULL, &b->midi_client);
    if (st == noErr) {
        MIDISourceCreate(b->midi_client, CFSTR("Focusrite Saffire 6 USB"), &b->midi_source);
        MIDIDestinationCreate(b->midi_client, CFSTR("Focusrite Saffire 6 USB"), midi_read_proc, b, &b->midi_dest);
    }

    if (pthread_create(&b->thread, NULL, midi_thread_main, b) != 0) {
        saffire_midi_stop(b);
        return NULL;
    }

    pthread_mutex_lock(&b->rl_mutex);
    while (!b->rl_ready) {
        pthread_cond_wait(&b->rl_cond, &b->rl_mutex);
    }
    pthread_mutex_unlock(&b->rl_mutex);
    return b;
}

void saffire_midi_stop(SaffireMIDIBridge *b) {
    if (!b) return;
    atomic_store_explicit(&b->running, false, memory_order_release);

    if (b->runloop) {
        CFRunLoopStop(b->runloop);
        pthread_join(b->thread, NULL);
        b->runloop = NULL;
    }

    if (b->midi_source) { MIDIEndpointDispose(b->midi_source); b->midi_source = 0; }
    if (b->midi_dest)   { MIDIEndpointDispose(b->midi_dest);   b->midi_dest   = 0; }
    if (b->midi_client) { MIDIClientDispose(b->midi_client);   b->midi_client = 0; }

    pthread_cond_destroy(&b->rl_cond);
    pthread_mutex_destroy(&b->rl_mutex);
    pthread_mutex_destroy(&b->usb_mutex);
    free(b);
}

void saffire_midi_get_stats(SaffireMIDIBridge *b, SaffireMIDIStats *stats) {
    if (!stats) return;
    memset(stats, 0, sizeof(*stats));
    if (!b) return;
    stats->connected   = atomic_load_explicit(&b->connected, memory_order_acquire);
    stats->rx_bytes    = atomic_load_explicit(&b->rx_bytes, memory_order_relaxed);
    stats->tx_bytes    = atomic_load_explicit(&b->tx_bytes, memory_order_relaxed);
    stats->rx_messages = atomic_load_explicit(&b->rx_messages, memory_order_relaxed);
    stats->tx_messages = atomic_load_explicit(&b->tx_messages, memory_order_relaxed);
}
