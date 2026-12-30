/*
 * Focusrite Saffire 6 USB (USB 1.1, VID 0x1235 PID 0x0010)
 * Native macOS IOKit USB Isochronous Audio Engine (v0.2.0)
 *
 * Features:
 *  - Native IOKit IOUSBDeviceInterface320 / IOUSBInterfaceInterface300 (zero external deps)
 *  - Full-duplex 24-bit S24_3LE streaming (4ch OUT on EP 0x01, 2ch IN on EP 0x82)
 *  - Supports 44.1 kHz & 48 kHz with UAC1 SET_CUR + PLL lock settle delay
 *  - Adaptive ring-buffer clock drift compensator for glitch-free multi-hour sessions
 *  - Proper handling of macOS IOUSBFamily short IN packets (kIOReturnUnderrun)
 */

#include "saffire_usb.h"
#include "ring_buffer.h"

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/usb/IOUSBLib.h>

#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* Isochronous scheduling tuning */
#define NUM_ISOCH_XFERS      6   /* Concurrent in-flight transfers per direction */
#define FRAMES_PER_XFER      8   /* 8 ms per transfer (8 USB 1.1 full-speed frames) */
#define MAX_OUT_PKT_BYTES    588 /* 49 frames * 12 bytes */
#define MAX_IN_PKT_BYTES     294 /* 49 frames * 6 bytes */

/* Ring buffer sizes (power of 2, in float samples)
 * 65536 floats / 4 ch = 16384 frames (~341 ms @ 48 kHz)
 * 32768 floats / 2 ch = 16384 frames (~341 ms @ 48 kHz) */
#define OUT_RB_SAMPLES       65536
#define IN_RB_SAMPLES        32768

/* Adaptive drift control parameters */
#define TARGET_OUT_FILL_MS   20  /* Sweet spot latency/stability cushion (~20 ms) */
#define DRIFT_DEADBAND_FRM   128 /* Allow +/-128 frames jitter before nudging */
#define DRIFT_CHECK_PERIOD   64  /* Evaluate drift once every 64 ms */

typedef struct SaffireIsochXfer {
    SaffireUSBDevice *dev;
    uint32_t          index;
    uint8_t          *buf;
    IOUSBIsocFrame    frames[FRAMES_PER_XFER];
    bool              in_flight;
} SaffireIsochXfer;

struct SaffireUSBDevice {
    IOUSBDeviceInterface320    **usb_dev;
    IOUSBInterfaceInterface300 **usb_intf;
    CFRunLoopSourceRef           async_source;

    uint8_t  out_pipe_ref;
    uint8_t  in_pipe_ref;
    uint8_t  out_ep_addr;
    uint8_t  in_ep_addr;
    uint16_t out_max_pkt;
    uint16_t in_max_pkt;

    uint32_t sample_rate;
    uint32_t sr_phase;       /* 0..9 accumulator for 44.1 kHz framing */
    uint32_t target_fill_frames;
    double   ema_out_fill;   /* Smoothed TX ring buffer fill (frames) */
    uint32_t drift_tick;     /* Counter (in ms) between drift checks */
    int32_t  pending_nudge;  /* -1, 0, or +1 frame adjustment for next ms */

    UInt64   next_out_frame;
    UInt64   next_in_frame;

    SaffireIsochXfer out_xfers[NUM_ISOCH_XFERS];
    SaffireIsochXfer in_xfers[NUM_ISOCH_XFERS];

    SaffireRingBuffer out_rb;
    SaffireRingBuffer in_rb;

    pthread_t         io_thread;
    CFRunLoopRef      io_runloop;
    pthread_mutex_t   rl_mutex;
    pthread_cond_t    rl_cond;
    bool              rl_ready;

    _Atomic bool      running;
    _Atomic uint64_t  out_packets_sent;
    _Atomic uint64_t  out_underruns;
    _Atomic uint64_t  out_usb_errors;
    _Atomic uint64_t  in_packets_received;
    _Atomic uint64_t  in_overruns;
    _Atomic uint64_t  in_usb_errors;
    _Atomic int32_t   drift_adjust_ppm;

    float             in_peak[SAFFIRE6_IN_CHANNELS];
    float             out_peak[SAFFIRE6_OUT_CHANNELS];
};

/* ---------------- Sample Conversion Helpers (Float32 <-> S24_3LE) ---------------- */

static inline void float_to_s24le(float sample, uint8_t dst[3]) {
    if (sample > 1.0f) sample = 1.0f;
    if (sample < -1.0f) sample = -1.0f;
    int32_t v = (int32_t)lrintf(sample * 8388607.0f);
    if (v > 8388607) v = 8388607;
    if (v < -8388608) v = -8388608;
    dst[0] = (uint8_t)(v & 0xFF);
    dst[1] = (uint8_t)((v >> 8) & 0xFF);
    dst[2] = (uint8_t)((v >> 16) & 0xFF);
}

static inline float s24le_to_float(const uint8_t src[3]) {
    int32_t v = (int32_t)src[0] | ((int32_t)src[1] << 8) | ((int32_t)src[2] << 16);
    if (v & 0x800000) {
        v |= ~0xFFFFFF;
    }
    return (float)v / 8388608.0f;
}

static inline uint32_t next_frame_count_for_ms(SaffireUSBDevice *dev) {
    uint32_t base;
    if (dev->sample_rate == SAFFIRE6_SR_48000) {
        base = 48;
    } else {
        /* 44100 Hz = 44.1 samples/ms -> 9 frames of 44 + 1 frame of 45 */
        base = (dev->sr_phase == 9) ? 45 : 44;
        dev->sr_phase = (dev->sr_phase + 1) % 10;
    }

    /* Apply gentle ±1 sample clock-drift nudge (max 1 sample per 64 ms = ±325 ppm) */
    if (dev->pending_nudge != 0) {
        int32_t adjusted = (int32_t)base + dev->pending_nudge;
        uint32_t max_frames = dev->out_max_pkt / SAFFIRE6_OUT_FRAME_BYTES;
        if (adjusted >= 40 && (uint32_t)adjusted <= max_frames) {
            base = (uint32_t)adjusted;
        }
        dev->pending_nudge = 0;
    }
    return base;
}

static void update_drift_controller(SaffireUSBDevice *dev) {
    uint32_t fill_frames = saffire_rb_available_read(&dev->out_rb) / SAFFIRE6_OUT_CHANNELS;
    /* Smooth EMA so Core Audio's block-size sawtooth does not trigger false nudges */
    dev->ema_out_fill = 0.94 * dev->ema_out_fill + 0.06 * (double)fill_frames;

    dev->drift_tick += FRAMES_PER_XFER;
    if (dev->drift_tick < DRIFT_CHECK_PERIOD) {
        return;
    }
    dev->drift_tick = 0;

    double error = dev->ema_out_fill - (double)dev->target_fill_frames;
    if (error > (double)DRIFT_DEADBAND_FRM) {
        /* Buffer slowly growing (host clock slightly faster than USB) -> consume 1 extra frame */
        dev->pending_nudge = +1;
        int32_t ppm = (int32_t)((1000000.0) / ((double)dev->sample_rate * (DRIFT_CHECK_PERIOD / 1000.0)));
        atomic_store_explicit(&dev->drift_adjust_ppm, ppm, memory_order_relaxed);
    } else if (error < -(double)DRIFT_DEADBAND_FRM && fill_frames > 0) {
        /* Buffer slowly draining (host clock slightly slower than USB) -> consume 1 fewer frame */
        dev->pending_nudge = -1;
        int32_t ppm = -(int32_t)((1000000.0) / ((double)dev->sample_rate * (DRIFT_CHECK_PERIOD / 1000.0)));
        atomic_store_explicit(&dev->drift_adjust_ppm, ppm, memory_order_relaxed);
    } else {
        atomic_store_explicit(&dev->drift_adjust_ppm, 0, memory_order_relaxed);
    }
}

/* ---------------- IOKit Discovery Helpers ---------------- */

static io_service_t find_saffire_usb_service(void) {
    CFMutableDictionaryRef matching = IOServiceMatching(kIOUSBDeviceClassName);
    if (!matching) {
        return IO_OBJECT_NULL;
    }

    SInt32 vid = SAFFIRE6_VID;
    SInt32 pid = SAFFIRE6_PID_USB11;
    CFNumberRef cf_vid = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &vid);
    CFNumberRef cf_pid = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &pid);
    CFDictionarySetValue(matching, CFSTR(kUSBVendorID), cf_vid);
    CFDictionarySetValue(matching, CFSTR(kUSBProductID), cf_pid);
    CFRelease(cf_vid);
    CFRelease(cf_pid);

    return IOServiceGetMatchingService(kIOMainPortDefault, matching);
}

static IOUSBDeviceInterface320 **create_usb_device_interface(io_service_t service) {
    IOCFPlugInInterface **plugin = NULL;
    SInt32 score = 0;
    kern_return_t kr = IOCreatePlugInInterfaceForService(
        service, kIOUSBDeviceUserClientTypeID, kIOCFPlugInInterfaceID, &plugin, &score);
    if (kr != kIOReturnSuccess || !plugin) {
        return NULL;
    }

    IOUSBDeviceInterface320 **dev_intf = NULL;
    HRESULT hr = (*plugin)->QueryInterface(
        plugin, CFUUIDGetUUIDBytes(kIOUSBDeviceInterfaceID320), (LPVOID *)&dev_intf);
    (*plugin)->Release(plugin);

    if (hr != 0 || !dev_intf) {
        return NULL;
    }
    return dev_intf;
}

static IOUSBInterfaceInterface300 **find_usb_interface(IOUSBDeviceInterface320 **usb_dev, uint8_t target_intf_num) {
    IOUSBFindInterfaceRequest req;
    req.bInterfaceClass    = kIOUSBFindInterfaceDontCare;
    req.bInterfaceSubClass = kIOUSBFindInterfaceDontCare;
    req.bInterfaceProtocol = kIOUSBFindInterfaceDontCare;
    req.bAlternateSetting  = kIOUSBFindInterfaceDontCare;

    io_iterator_t iter = IO_OBJECT_NULL;
    IOReturn ret = (*usb_dev)->CreateInterfaceIterator(usb_dev, &req, &iter);
    if (ret != kIOReturnSuccess || !iter) {
        return NULL;
    }

    IOUSBInterfaceInterface300 **found = NULL;
    io_service_t intf_svc;
    while ((intf_svc = IOIteratorNext(iter)) != IO_OBJECT_NULL) {
        IOCFPlugInInterface **plugin = NULL;
        SInt32 score = 0;
        kern_return_t kr = IOCreatePlugInInterfaceForService(
            intf_svc, kIOUSBInterfaceUserClientTypeID, kIOCFPlugInInterfaceID, &plugin, &score);
        IOObjectRelease(intf_svc);

        if (kr != kIOReturnSuccess || !plugin) {
            continue;
        }

        IOUSBInterfaceInterface300 **intf = NULL;
        HRESULT hr = (*plugin)->QueryInterface(
            plugin, CFUUIDGetUUIDBytes(kIOUSBInterfaceInterfaceID300), (LPVOID *)&intf);
        (*plugin)->Release(plugin);

        if (hr != 0 || !intf) {
            continue;
        }

        UInt8 intf_num = 0xFF;
        (*intf)->GetInterfaceNumber(intf, &intf_num);
        if (intf_num == target_intf_num) {
            found = intf;
            break;
        }
        (*intf)->Release(intf);
    }

    IOObjectRelease(iter);
    return found;
}

static int set_endpoint_sample_rate(IOUSBInterfaceInterface300 **intf, uint8_t ep_addr, uint32_t sample_rate) {
    uint8_t rate_bytes[3] = {
        (uint8_t)(sample_rate & 0xFF),
        (uint8_t)((sample_rate >> 8) & 0xFF),
        (uint8_t)((sample_rate >> 16) & 0xFF)
    };

    IOUSBDevRequest req;
    memset(&req, 0, sizeof(req));
    req.bmRequestType = USBmakebmRequestType(kUSBOut, kUSBClass, kUSBEndpoint); /* 0x22 */
    req.bRequest      = 0x01;   /* UAC1 SET_CUR */
    req.wValue        = 0x0100; /* SAMPLING_FREQ_CONTROL << 8 */
    req.wIndex        = ep_addr;
    req.wLength       = sizeof(rate_bytes);
    req.pData         = rate_bytes;

    IOReturn ret = (*intf)->ControlRequest(intf, 0, &req);
    return (ret == kIOReturnSuccess) ? 0 : (int)ret;
}

static int discover_isoc_pipes(SaffireUSBDevice *dev) {
    UInt8 num_eps = 0;
    IOReturn ret = (*dev->usb_intf)->GetNumEndpoints(dev->usb_intf, &num_eps);
    if (ret != kIOReturnSuccess) {
        return (int)ret;
    }

    dev->out_pipe_ref = 0;
    dev->in_pipe_ref  = 0;

    for (UInt8 pipe = 1; pipe <= num_eps; pipe++) {
        UInt8 direction = 0, number = 0, transfer_type = 0, interval = 0;
        UInt16 max_pkt = 0;
        ret = (*dev->usb_intf)->GetPipeProperties(
            dev->usb_intf, pipe, &direction, &number, &transfer_type, &max_pkt, &interval);
        if (ret != kIOReturnSuccess) {
            continue;
        }
        if (transfer_type == kUSBIsoc && direction == kUSBOut && dev->out_pipe_ref == 0) {
            dev->out_pipe_ref = pipe;
            dev->out_ep_addr  = number;
            dev->out_max_pkt  = max_pkt;
        } else if (transfer_type == kUSBIsoc && direction == kUSBIn && dev->in_pipe_ref == 0) {
            dev->in_pipe_ref = pipe;
            dev->in_ep_addr  = (uint8_t)(0x80 | number);
            dev->in_max_pkt  = max_pkt;
        }
    }

    if (dev->out_pipe_ref == 0 || dev->in_pipe_ref == 0) {
        return kIOReturnNotFound;
    }
    return 0;
}

/* ---------------- Isochronous Transfer Submission & Callbacks ---------------- */

static void submit_out_xfer(SaffireIsochXfer *xfer);
static void submit_in_xfer(SaffireIsochXfer *xfer);

static void out_isoch_callback(void *refcon, IOReturn result, void *arg0) {
    (void)arg0;
    SaffireIsochXfer *xfer = (SaffireIsochXfer *)refcon;
    SaffireUSBDevice *dev = xfer->dev;
    xfer->in_flight = false;

    if (result != kIOReturnSuccess && result != kIOReturnAborted) {
        atomic_fetch_add_explicit(&dev->out_usb_errors, 1, memory_order_relaxed);
    }

    if (!atomic_load_explicit(&dev->running, memory_order_acquire)) {
        return;
    }

    update_drift_controller(dev);
    submit_out_xfer(xfer);
}

static void submit_out_xfer(SaffireIsochXfer *xfer) {
    SaffireUSBDevice *dev = xfer->dev;
    uint8_t *dst = xfer->buf;

    for (int f = 0; f < FRAMES_PER_XFER; f++) {
        uint32_t nframes = next_frame_count_for_ms(dev);
        uint32_t nsamples = nframes * SAFFIRE6_OUT_CHANNELS;
        uint32_t nbytes = nframes * SAFFIRE6_OUT_FRAME_BYTES;

        if (nbytes > dev->out_max_pkt) {
            nbytes = dev->out_max_pkt;
            nframes = nbytes / SAFFIRE6_OUT_FRAME_BYTES;
            nsamples = nframes * SAFFIRE6_OUT_CHANNELS;
        }

        float tmp[49 * SAFFIRE6_OUT_CHANNELS];
        uint32_t got = saffire_rb_read(&dev->out_rb, tmp, nsamples);
        if (got < nsamples) {
            memset(tmp + got, 0, (nsamples - got) * sizeof(float));
            atomic_fetch_add_explicit(&dev->out_underruns, 1, memory_order_relaxed);
        }

        for (uint32_t i = 0; i < nframes; i++) {
            for (uint32_t ch = 0; ch < SAFFIRE6_OUT_CHANNELS; ch++) {
                float s = tmp[i * SAFFIRE6_OUT_CHANNELS + ch];
                float a = fabsf(s);
                if (a > dev->out_peak[ch]) {
                    dev->out_peak[ch] = a;
                }
                float_to_s24le(s, dst);
                dst += 3;
            }
        }

        xfer->frames[f].frStatus   = 0;
        xfer->frames[f].frReqCount = (UInt16)nbytes;
        xfer->frames[f].frActCount = 0;
    }

    UInt64 start_frame = dev->next_out_frame;
    dev->next_out_frame += FRAMES_PER_XFER;
    xfer->in_flight = true;

    IOReturn ret = (*dev->usb_intf)->WriteIsochPipeAsync(
        dev->usb_intf,
        dev->out_pipe_ref,
        xfer->buf,
        start_frame,
        FRAMES_PER_XFER,
        xfer->frames,
        out_isoch_callback,
        xfer);

    if (ret == kIOReturnSuccess) {
        atomic_fetch_add_explicit(&dev->out_packets_sent, FRAMES_PER_XFER, memory_order_relaxed);
    } else {
        xfer->in_flight = false;
        atomic_fetch_add_explicit(&dev->out_usb_errors, 1, memory_order_relaxed);
        AbsoluteTime at_time;
        UInt64 cur_frame = 0;
        if ((*dev->usb_intf)->GetBusFrameNumber(dev->usb_intf, &cur_frame, &at_time) == kIOReturnSuccess) {
            dev->next_out_frame = cur_frame + 16;
        }
    }
}

static void in_isoch_callback(void *refcon, IOReturn result, void *arg0) {
    (void)arg0;
    SaffireIsochXfer *xfer = (SaffireIsochXfer *)refcon;
    SaffireUSBDevice *dev = xfer->dev;
    xfer->in_flight = false;

    /* On macOS IOUSBFamily, short isochronous IN packets (e.g. 288 B < 294 B maxPacketSize)
     * complete with kIOReturnUnderrun, which is normal and contains valid audio in frActCount. */
    if (result == kIOReturnSuccess || result == kIOReturnUnderrun) {
        const uint8_t *src = xfer->buf;
        for (int f = 0; f < FRAMES_PER_XFER; f++) {
            uint16_t req_bytes = xfer->frames[f].frReqCount;
            uint16_t act_bytes = xfer->frames[f].frActCount;
            IOReturn st = xfer->frames[f].frStatus;

            if ((st == kIOReturnSuccess || st == kIOReturnUnderrun) &&
                act_bytes >= SAFFIRE6_IN_FRAME_BYTES) {
                uint32_t nframes = act_bytes / SAFFIRE6_IN_FRAME_BYTES;
                if (nframes > 49) nframes = 49;

                float tmp[49 * SAFFIRE6_IN_CHANNELS];
                const uint8_t *p = src;
                for (uint32_t i = 0; i < nframes; i++) {
                    for (uint32_t ch = 0; ch < SAFFIRE6_IN_CHANNELS; ch++) {
                        float s = s24le_to_float(p);
                        p += 3;
                        float a = fabsf(s);
                        if (a > dev->in_peak[ch]) {
                            dev->in_peak[ch] = a;
                        }
                        tmp[i * SAFFIRE6_IN_CHANNELS + ch] = s;
                    }
                }

                uint32_t nsamples = nframes * SAFFIRE6_IN_CHANNELS;
                uint32_t written = saffire_rb_write(&dev->in_rb, tmp, nsamples);
                if (written < nsamples) {
                    atomic_fetch_add_explicit(&dev->in_overruns, 1, memory_order_relaxed);
                }
                atomic_fetch_add_explicit(&dev->in_packets_received, 1, memory_order_relaxed);
            }
            src += req_bytes;
        }
    } else if (result != kIOReturnAborted) {
        atomic_fetch_add_explicit(&dev->in_usb_errors, 1, memory_order_relaxed);
    }

    if (!atomic_load_explicit(&dev->running, memory_order_acquire)) {
        return;
    }

    submit_in_xfer(xfer);
}

static void submit_in_xfer(SaffireIsochXfer *xfer) {
    SaffireUSBDevice *dev = xfer->dev;
    UInt16 pkt_size = dev->in_max_pkt;
    if (pkt_size > MAX_IN_PKT_BYTES) {
        pkt_size = MAX_IN_PKT_BYTES;
    }

    for (int f = 0; f < FRAMES_PER_XFER; f++) {
        xfer->frames[f].frStatus   = 0;
        xfer->frames[f].frReqCount = pkt_size;
        xfer->frames[f].frActCount = 0;
    }

    UInt64 start_frame = dev->next_in_frame;
    dev->next_in_frame += FRAMES_PER_XFER;
    xfer->in_flight = true;

    IOReturn ret = (*dev->usb_intf)->ReadIsochPipeAsync(
        dev->usb_intf,
        dev->in_pipe_ref,
        xfer->buf,
        start_frame,
        FRAMES_PER_XFER,
        xfer->frames,
        in_isoch_callback,
        xfer);

    if (ret != kIOReturnSuccess) {
        xfer->in_flight = false;
        atomic_fetch_add_explicit(&dev->in_usb_errors, 1, memory_order_relaxed);
        AbsoluteTime at_time;
        UInt64 cur_frame = 0;
        if ((*dev->usb_intf)->GetBusFrameNumber(dev->usb_intf, &cur_frame, &at_time) == kIOReturnSuccess) {
            dev->next_in_frame = cur_frame + 16;
        }
    }
}

/* ---------------- Dedicated USB CFRunLoop Thread ---------------- */

static void *usb_io_thread_main(void *arg) {
    SaffireUSBDevice *dev = (SaffireUSBDevice *)arg;

    struct sched_param sp;
    memset(&sp, 0, sizeof(sp));
    sp.sched_priority = sched_get_priority_max(SCHED_FIFO);
    pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);

    CFRunLoopRef rl = CFRunLoopGetCurrent();
    CFRunLoopAddSource(rl, dev->async_source, kCFRunLoopDefaultMode);

    pthread_mutex_lock(&dev->rl_mutex);
    dev->io_runloop = rl;
    dev->rl_ready = true;
    pthread_cond_signal(&dev->rl_cond);
    pthread_mutex_unlock(&dev->rl_mutex);

    AbsoluteTime at_time;
    UInt64 cur_frame = 0;
    IOReturn ret = (*dev->usb_intf)->GetBusFrameNumber(dev->usb_intf, &cur_frame, &at_time);
    if (ret != kIOReturnSuccess) {
        cur_frame = 0;
    }

    dev->next_out_frame = cur_frame + 24;
    dev->next_in_frame  = cur_frame + 24;

    for (int i = 0; i < NUM_ISOCH_XFERS; i++) {
        submit_out_xfer(&dev->out_xfers[i]);
        submit_in_xfer(&dev->in_xfers[i]);
    }

    CFRunLoopRun();

    CFRunLoopRemoveSource(rl, dev->async_source, kCFRunLoopDefaultMode);
    return NULL;
}

/* ---------------- Public API ---------------- */

bool saffire_usb_is_present(void) {
    io_service_t svc = find_saffire_usb_service();
    if (svc == IO_OBJECT_NULL) {
        return false;
    }
    IOObjectRelease(svc);
    return true;
}

int saffire_usb_probe(void) {
    io_service_t svc = find_saffire_usb_service();
    if (svc == IO_OBJECT_NULL) {
        fprintf(stderr, "[probe] No se encontró Focusrite Saffire 6 USB 1.1 (VID 0x%04x, PID 0x%04x).\n",
                SAFFIRE6_VID, SAFFIRE6_PID_USB11);
        return -1;
    }

    IOUSBDeviceInterface320 **usb_dev = create_usb_device_interface(svc);
    IOObjectRelease(svc);
    if (!usb_dev) {
        fprintf(stderr, "[probe] Error creando IOUSBDeviceInterface.\n");
        return -2;
    }

    UInt16 vid = 0, pid = 0, rel = 0;
    UInt8 speed = 0, num_cfgs = 0;
    (*usb_dev)->GetDeviceVendor(usb_dev, &vid);
    (*usb_dev)->GetDeviceProduct(usb_dev, &pid);
    (*usb_dev)->GetDeviceReleaseNumber(usb_dev, &rel);
    (*usb_dev)->GetDeviceSpeed(usb_dev, &speed);
    (*usb_dev)->GetNumberOfConfigurations(usb_dev, &num_cfgs);

    const char *speed_str = (speed == kUSBDeviceSpeedLow)  ? "Low (1.5 Mbps)" :
                            (speed == kUSBDeviceSpeedFull) ? "Full / USB 1.1 (12 Mbps)" :
                            (speed == kUSBDeviceSpeedHigh) ? "High / USB 2.0 (480 Mbps)" : "Unknown";

    printf("=== Focusrite Saffire 6 USB Detectada ===\n");
    printf("  VID: 0x%04x  PID: 0x%04x  Release: 0x%04x\n", vid, pid, rel);
    printf("  Velocidad: %s  Configuraciones: %u\n", speed_str, num_cfgs);

    /* Probe Audio Interface 0 */
    IOUSBInterfaceInterface300 **intf0 = find_usb_interface(usb_dev, SAFFIRE6_AUDIO_INTERFACE);
    if (intf0) {
        IOReturn ret = (*intf0)->USBInterfaceOpen(intf0);
        if (ret == kIOReturnSuccess) {
            ret = (*intf0)->SetAlternateInterface(intf0, SAFFIRE6_ALT_STREAMING);
            printf("  [Audio] Interface 0 Alt 1: 0x%08x (%s)\n", ret, ret == kIOReturnSuccess ? "OK" : "ERROR");
            UInt8 num_eps = 0;
            (*intf0)->GetNumEndpoints(intf0, &num_eps);
            for (UInt8 p = 1; p <= num_eps; p++) {
                UInt8 dir = 0, num = 0, type = 0, interval = 0;
                UInt16 max_pkt = 0;
                if ((*intf0)->GetPipeProperties(intf0, p, &dir, &num, &type, &max_pkt, &interval) == kIOReturnSuccess) {
                    uint8_t ep_addr = (dir == kUSBIn) ? (uint8_t)(0x80 | num) : num;
                    printf("    Pipe %u: EP 0x%02x (%s, ISOCH) maxPacket=%u B\n",
                           p, ep_addr, dir == kUSBIn ? "IN" : "OUT", max_pkt);
                }
            }
            int sr_ret = set_endpoint_sample_rate(intf0, SAFFIRE6_EP_OUT_ADDR, SAFFIRE6_SR_48000);
            printf("    SET_CUR 48000 Hz: 0x%08x (%s)\n", sr_ret, sr_ret == 0 ? "OK" : "ERROR");
            (*intf0)->SetAlternateInterface(intf0, SAFFIRE6_ALT_IDLE);
            (*intf0)->USBInterfaceClose(intf0);
        } else {
            printf("  [Audio] Interface 0 ocupada (0x%08x — probablemente activa en Core Audio)\n", ret);
        }
        (*intf0)->Release(intf0);
    }

    /* Probe MIDI Interface 1 */
    IOUSBInterfaceInterface300 **intf1 = find_usb_interface(usb_dev, SAFFIRE6_MIDI_INTERFACE);
    if (intf1) {
        IOReturn ret = (*intf1)->USBInterfaceOpen(intf1);
        if (ret == kIOReturnSuccess) {
            UInt8 num_eps = 0;
            (*intf1)->GetNumEndpoints(intf1, &num_eps);
            printf("  [MIDI]  Interface 1 (%u endpoints):\n", num_eps);
            for (UInt8 p = 1; p <= num_eps; p++) {
                UInt8 dir = 0, num = 0, type = 0, interval = 0;
                UInt16 max_pkt = 0;
                if ((*intf1)->GetPipeProperties(intf1, p, &dir, &num, &type, &max_pkt, &interval) == kIOReturnSuccess) {
                    uint8_t ep_addr = (dir == kUSBIn) ? (uint8_t)(0x80 | num) : num;
                    printf("    Pipe %u: EP 0x%02x (%s, INT) maxPacket=%u B\n",
                           p, ep_addr, dir == kUSBIn ? "IN" : "OUT", max_pkt);
                }
            }
            (*intf1)->USBInterfaceClose(intf1);
        } else {
            printf("  [MIDI]  Interface 1 ocupada (0x%08x — probablemente activa en Saffire 6 Control)\n", ret);
        }
        (*intf1)->Release(intf1);
    }

    (*usb_dev)->Release(usb_dev);
    return 0;
}

SaffireUSBDevice *saffire_usb_open(int *out_err) {
    if (out_err) *out_err = 0;

    io_service_t svc = find_saffire_usb_service();
    if (svc == IO_OBJECT_NULL) {
        if (out_err) *out_err = kIOReturnNotFound;
        return NULL;
    }

    IOUSBDeviceInterface320 **usb_dev = create_usb_device_interface(svc);
    IOObjectRelease(svc);
    if (!usb_dev) {
        if (out_err) *out_err = kIOReturnNoResources;
        return NULL;
    }

    if ((*usb_dev)->USBDeviceOpen(usb_dev) == kIOReturnSuccess) {
        UInt8 cur_cfg = 0;
        (*usb_dev)->GetConfiguration(usb_dev, &cur_cfg);
        if (cur_cfg == 0) {
            IOUSBConfigurationDescriptorPtr cfg_desc = NULL;
            if ((*usb_dev)->GetConfigurationDescriptorPtr(usb_dev, 0, &cfg_desc) == kIOReturnSuccess && cfg_desc) {
                (*usb_dev)->SetConfiguration(usb_dev, cfg_desc->bConfigurationValue);
            }
        }
        (*usb_dev)->USBDeviceClose(usb_dev);
    }

    IOUSBInterfaceInterface300 **usb_intf = find_usb_interface(usb_dev, SAFFIRE6_AUDIO_INTERFACE);
    if (!usb_intf) {
        (*usb_dev)->Release(usb_dev);
        if (out_err) *out_err = kIOReturnNotFound;
        return NULL;
    }

    IOReturn ret = (*usb_intf)->USBInterfaceOpen(usb_intf);
    if (ret != kIOReturnSuccess) {
        (*usb_intf)->Release(usb_intf);
        (*usb_dev)->Release(usb_dev);
        if (out_err) *out_err = (int)ret;
        return NULL;
    }

    SaffireUSBDevice *dev = (SaffireUSBDevice *)calloc(1, sizeof(SaffireUSBDevice));
    if (!dev) {
        (*usb_intf)->USBInterfaceClose(usb_intf);
        (*usb_intf)->Release(usb_intf);
        (*usb_dev)->Release(usb_dev);
        if (out_err) *out_err = kIOReturnNoMemory;
        return NULL;
    }

    dev->usb_dev  = usb_dev;
    dev->usb_intf = usb_intf;
    pthread_mutex_init(&dev->rl_mutex, NULL);
    pthread_cond_init(&dev->rl_cond, NULL);
    atomic_init(&dev->running, false);

    if (saffire_rb_init(&dev->out_rb, OUT_RB_SAMPLES) != 0 ||
        saffire_rb_init(&dev->in_rb,  IN_RB_SAMPLES) != 0) {
        saffire_usb_close(dev);
        if (out_err) *out_err = kIOReturnNoMemory;
        return NULL;
    }

    for (int i = 0; i < NUM_ISOCH_XFERS; i++) {
        dev->out_xfers[i].dev   = dev;
        dev->out_xfers[i].index = (uint32_t)i;
        dev->out_xfers[i].buf   = (uint8_t *)calloc(FRAMES_PER_XFER, MAX_OUT_PKT_BYTES);

        dev->in_xfers[i].dev    = dev;
        dev->in_xfers[i].index  = (uint32_t)i;
        dev->in_xfers[i].buf    = (uint8_t *)calloc(FRAMES_PER_XFER, MAX_IN_PKT_BYTES);
        if (!dev->out_xfers[i].buf || !dev->in_xfers[i].buf) {
            saffire_usb_close(dev);
            if (out_err) *out_err = kIOReturnNoMemory;
            return NULL;
        }
    }

    ret = (*dev->usb_intf)->CreateInterfaceAsyncEventSource(dev->usb_intf, &dev->async_source);
    if (ret != kIOReturnSuccess || !dev->async_source) {
        saffire_usb_close(dev);
        if (out_err) *out_err = (int)ret;
        return NULL;
    }

    return dev;
}

int saffire_usb_start(SaffireUSBDevice *dev, uint32_t sample_rate) {
    if (!dev) return -1;
    if (sample_rate != SAFFIRE6_SR_44100 && sample_rate != SAFFIRE6_SR_48000) {
        return kIOReturnUnsupported;
    }
    if (atomic_load_explicit(&dev->running, memory_order_acquire)) {
        if (dev->sample_rate == sample_rate) {
            return 0;
        }
        saffire_usb_stop(dev);
    }

    IOReturn ret = (*dev->usb_intf)->SetAlternateInterface(dev->usb_intf, SAFFIRE6_ALT_STREAMING);
    if (ret != kIOReturnSuccess) {
        return (int)ret;
    }

    int err = discover_isoc_pipes(dev);
    if (err != 0) {
        (*dev->usb_intf)->SetAlternateInterface(dev->usb_intf, SAFFIRE6_ALT_IDLE);
        return err;
    }

    set_endpoint_sample_rate(dev->usb_intf, dev->out_ep_addr, sample_rate);
    set_endpoint_sample_rate(dev->usb_intf, dev->in_ep_addr,  sample_rate);
    usleep(300000); /* 300 ms PLL settle time */

    dev->sample_rate = sample_rate;
    dev->sr_phase = 0;
    dev->target_fill_frames = (sample_rate / 1000) * TARGET_OUT_FILL_MS;
    dev->ema_out_fill = (double)dev->target_fill_frames;
    dev->drift_tick = 0;
    dev->pending_nudge = 0;

    saffire_rb_reset(&dev->out_rb);
    saffire_rb_reset(&dev->in_rb);

    /* Pre-fill target_fill_frames (~20 ms) of silence */
    uint32_t prefill_frames = dev->target_fill_frames;
    float zeros[256 * SAFFIRE6_OUT_CHANNELS];
    memset(zeros, 0, sizeof(zeros));
    while (prefill_frames > 0) {
        uint32_t chunk = (prefill_frames > 256) ? 256 : prefill_frames;
        saffire_rb_write(&dev->out_rb, zeros, chunk * SAFFIRE6_OUT_CHANNELS);
        prefill_frames -= chunk;
    }

    atomic_store_explicit(&dev->out_packets_sent, 0, memory_order_relaxed);
    atomic_store_explicit(&dev->out_underruns, 0, memory_order_relaxed);
    atomic_store_explicit(&dev->out_usb_errors, 0, memory_order_relaxed);
    atomic_store_explicit(&dev->in_packets_received, 0, memory_order_relaxed);
    atomic_store_explicit(&dev->in_overruns, 0, memory_order_relaxed);
    atomic_store_explicit(&dev->in_usb_errors, 0, memory_order_relaxed);
    atomic_store_explicit(&dev->drift_adjust_ppm, 0, memory_order_relaxed);
    saffire_usb_reset_peaks(dev);

    dev->rl_ready = false;
    atomic_store_explicit(&dev->running, true, memory_order_release);

    if (pthread_create(&dev->io_thread, NULL, usb_io_thread_main, dev) != 0) {
        atomic_store_explicit(&dev->running, false, memory_order_release);
        (*dev->usb_intf)->SetAlternateInterface(dev->usb_intf, SAFFIRE6_ALT_IDLE);
        return -1;
    }

    pthread_mutex_lock(&dev->rl_mutex);
    while (!dev->rl_ready) {
        pthread_cond_wait(&dev->rl_cond, &dev->rl_mutex);
    }
    pthread_mutex_unlock(&dev->rl_mutex);

    return 0;
}

void saffire_usb_stop(SaffireUSBDevice *dev) {
    if (!dev) return;
    if (!atomic_exchange_explicit(&dev->running, false, memory_order_acq_rel)) {
        return;
    }

    if (dev->usb_intf) {
        if (dev->out_pipe_ref) (*dev->usb_intf)->AbortPipe(dev->usb_intf, dev->out_pipe_ref);
        if (dev->in_pipe_ref)  (*dev->usb_intf)->AbortPipe(dev->usb_intf, dev->in_pipe_ref);
    }

    if (dev->io_runloop) {
        CFRunLoopStop(dev->io_runloop);
    }

    pthread_join(dev->io_thread, NULL);
    dev->io_runloop = NULL;

    if (dev->usb_intf) {
        (*dev->usb_intf)->SetAlternateInterface(dev->usb_intf, SAFFIRE6_ALT_IDLE);
    }
}

void saffire_usb_close(SaffireUSBDevice *dev) {
    if (!dev) return;

    saffire_usb_stop(dev);

    if (dev->async_source) {
        CFRelease(dev->async_source);
        dev->async_source = NULL;
    }
    if (dev->usb_intf) {
        (*dev->usb_intf)->USBInterfaceClose(dev->usb_intf);
        (*dev->usb_intf)->Release(dev->usb_intf);
        dev->usb_intf = NULL;
    }
    if (dev->usb_dev) {
        (*dev->usb_dev)->Release(dev->usb_dev);
        dev->usb_dev = NULL;
    }

    for (int i = 0; i < NUM_ISOCH_XFERS; i++) {
        free(dev->out_xfers[i].buf);
        free(dev->in_xfers[i].buf);
    }
    saffire_rb_destroy(&dev->out_rb);
    saffire_rb_destroy(&dev->in_rb);

    pthread_cond_destroy(&dev->rl_cond);
    pthread_mutex_destroy(&dev->rl_mutex);
    free(dev);
}

uint32_t saffire_usb_write_output(SaffireUSBDevice *dev, const float *interleaved_4ch, uint32_t num_frames) {
    if (!dev || !interleaved_4ch || num_frames == 0) return 0;
    uint32_t samples_written = saffire_rb_write(&dev->out_rb, interleaved_4ch, num_frames * SAFFIRE6_OUT_CHANNELS);
    return samples_written / SAFFIRE6_OUT_CHANNELS;
}

uint32_t saffire_usb_read_input(SaffireUSBDevice *dev, float *interleaved_2ch, uint32_t num_frames) {
    if (!dev || !interleaved_2ch || num_frames == 0) return 0;
    uint32_t samples_read = saffire_rb_read(&dev->in_rb, interleaved_2ch, num_frames * SAFFIRE6_IN_CHANNELS);
    return samples_read / SAFFIRE6_IN_CHANNELS;
}

void saffire_usb_get_stats(SaffireUSBDevice *dev, SaffireUSBStats *stats) {
    if (!dev || !stats) return;
    stats->out_packets_sent    = atomic_load_explicit(&dev->out_packets_sent, memory_order_relaxed);
    stats->out_underruns       = atomic_load_explicit(&dev->out_underruns, memory_order_relaxed);
    stats->out_usb_errors      = atomic_load_explicit(&dev->out_usb_errors, memory_order_relaxed);
    stats->in_packets_received = atomic_load_explicit(&dev->in_packets_received, memory_order_relaxed);
    stats->in_overruns         = atomic_load_explicit(&dev->in_overruns, memory_order_relaxed);
    stats->in_usb_errors       = atomic_load_explicit(&dev->in_usb_errors, memory_order_relaxed);
    stats->out_rb_fill_frames  = saffire_rb_available_read(&dev->out_rb) / SAFFIRE6_OUT_CHANNELS;
    stats->in_rb_fill_frames   = saffire_rb_available_read(&dev->in_rb) / SAFFIRE6_IN_CHANNELS;
    stats->drift_adjust_ppm    = atomic_load_explicit(&dev->drift_adjust_ppm, memory_order_relaxed);
    memcpy(stats->in_peak,  dev->in_peak,  sizeof(stats->in_peak));
    memcpy(stats->out_peak, dev->out_peak, sizeof(stats->out_peak));
}

void saffire_usb_reset_peaks(SaffireUSBDevice *dev) {
    if (!dev) return;
    memset(dev->in_peak,  0, sizeof(dev->in_peak));
    memset(dev->out_peak, 0, sizeof(dev->out_peak));
}
