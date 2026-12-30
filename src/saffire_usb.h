#ifndef SAFFIRE_USB_H
#define SAFFIRE_USB_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Focusrite Saffire 6 USB (USB 1.1 variant) identifiers */
#define SAFFIRE6_VID               0x1235
#define SAFFIRE6_PID_USB11         0x0010

/* Audio format constants (verified on live hardware & Linux ALSA quirks) */
#define SAFFIRE6_OUT_CHANNELS      4   /* Main 1-2 + Cue/Headphone 3-4 */
#define SAFFIRE6_IN_CHANNELS       2   /* Mic/Line/Inst In 1-2 */
#define SAFFIRE6_BYTES_PER_SAMPLE  3   /* S24_3LE (24-bit signed little-endian) */
#define SAFFIRE6_OUT_FRAME_BYTES   (SAFFIRE6_OUT_CHANNELS * SAFFIRE6_BYTES_PER_SAMPLE) /* 12 */
#define SAFFIRE6_IN_FRAME_BYTES    (SAFFIRE6_IN_CHANNELS  * SAFFIRE6_BYTES_PER_SAMPLE) /* 6  */

#define SAFFIRE6_AUDIO_INTERFACE   0
#define SAFFIRE6_MIDI_INTERFACE    1
#define SAFFIRE6_ALT_IDLE          0
#define SAFFIRE6_ALT_STREAMING     1

#define SAFFIRE6_EP_OUT_ADDR       0x01
#define SAFFIRE6_EP_IN_ADDR        0x82
#define SAFFIRE6_EP_MIDI_OUT_ADDR  0x03
#define SAFFIRE6_EP_MIDI_IN_ADDR   0x84

/* Supported sample rates */
#define SAFFIRE6_SR_44100          44100
#define SAFFIRE6_SR_48000          48000

typedef struct SaffireUSBDevice SaffireUSBDevice;

typedef struct {
    uint64_t out_packets_sent;
    uint64_t out_underruns;
    uint64_t out_usb_errors;
    uint64_t in_packets_received;
    uint64_t in_overruns;
    uint64_t in_usb_errors;
    uint32_t out_rb_fill_frames;
    uint32_t in_rb_fill_frames;
    int32_t  drift_adjust_ppm;
    float    in_peak[SAFFIRE6_IN_CHANNELS];
    float    out_peak[SAFFIRE6_OUT_CHANNELS];
} SaffireUSBStats;

/* Probe connected Saffire 6 USB (both Audio Interface 0 and MIDI Interface 1) */
int saffire_usb_probe(void);

/* Check quickly if the Saffire 6 USB 1.1 device is currently present on the USB bus */
bool saffire_usb_is_present(void);

/* Allocate and open the USB device + audio interface (does not start streaming yet) */
SaffireUSBDevice *saffire_usb_open(int *out_err);

/* Close and free the USB device (stops streaming if active) */
void saffire_usb_close(SaffireUSBDevice *dev);

/* Start full-duplex isochronous audio streaming at sample_rate (44100 or 48000) */
int saffire_usb_start(SaffireUSBDevice *dev, uint32_t sample_rate);

/* Stop isochronous audio streaming and return interface to alt setting 0 */
void saffire_usb_stop(SaffireUSBDevice *dev);

/* Real-time safe: write interleaved Float32 output frames (4 ch/frame) into TX ring buffer. */
uint32_t saffire_usb_write_output(SaffireUSBDevice *dev, const float *interleaved_4ch, uint32_t num_frames);

/* Real-time safe: read interleaved Float32 input frames (2 ch/frame) from RX ring buffer. */
uint32_t saffire_usb_read_input(SaffireUSBDevice *dev, float *interleaved_2ch, uint32_t num_frames);

/* Retrieve current streaming statistics, buffer fill, drift compensation & peaks */
void saffire_usb_get_stats(SaffireUSBDevice *dev, SaffireUSBStats *stats);

/* Reset peak meters */
void saffire_usb_reset_peaks(SaffireUSBDevice *dev);

#ifdef __cplusplus
}
#endif

#endif /* SAFFIRE_USB_H */
