#ifndef SAFFIRE_PROTOCOL_H
#define SAFFIRE_PROTOCOL_H

#include <stdint.h>

/*
 * Shared Core Audio custom property selectors & telemetry struct
 * between Saffire6USB.driver (HAL plugin) and Saffire 6 Control.app.
 */

#define SAFFIRE_DEVICE_UID             "com.community.saffire6usb.device"

/* Custom Core Audio property selectors (4-char codes) */
#define kSaffireProp_RoutingMode       'sfRT'  /* UInt32: SaffireOutputRoutingMode */
#define kSaffireProp_InputMode         'sfIM'  /* UInt32: SaffireInputRoutingMode  */
#define kSaffireProp_InputHPF          'sfHP'  /* UInt32: 0 = off, 1 = 80 Hz HPF   */
#define kSaffireProp_InputPhaseInv2    'sfPH'  /* UInt32: 0 = normal, 1 = invert Ch2 */
#define kSaffireProp_OutputLimiter     'sfLM'  /* UInt32: 0 = off, 1 = soft limiter */
#define kSaffireProp_InputGainDB       'sfIG'  /* Float32: 0.0f .. 18.0f dB        */
#define kSaffireProp_Telemetry         'sfTL'  /* SaffireTelemetry (read-only)     */

typedef enum {
    SAFFIRE_OUT_DISCRETE_4CH = 0,  /* Independent Main 1-2 & Cue/HP 3-4 (DAW / DJ) */
    SAFFIRE_OUT_MIRROR_12_34 = 1,  /* Mirror Main 1-2 -> Cue/HP 3-4 (Stereo apps)  */
    SAFFIRE_OUT_MONO_CHECK   = 2   /* Sum L+R to mono on all 4 outputs (Mix check) */
} SaffireOutputRoutingMode;

typedef enum {
    SAFFIRE_IN_STEREO        = 0,  /* In 1 -> L, In 2 -> R */
    SAFFIRE_IN_MONO_CH1      = 1,  /* In 1 -> L+R (fixes left-ear-only mic in Zoom/OBS) */
    SAFFIRE_IN_MONO_CH2      = 2,  /* In 2 -> L+R */
    SAFFIRE_IN_SUM_MONO      = 3   /* (In 1 + In 2) * 0.5 -> L+R */
} SaffireInputRoutingMode;

typedef struct {
    uint32_t version;
    uint32_t usb_connected;
    uint32_t io_running;
    uint32_t sample_rate;
    uint32_t out_rb_fill_frames;
    uint32_t in_rb_fill_frames;
    int32_t  drift_adjust_ppm;
    uint32_t reserved;
    uint64_t out_packets_sent;
    uint64_t in_packets_received;
    uint64_t out_underruns;
    uint64_t in_overruns;
    uint64_t usb_errors;
    float    in_peak[2];
    float    out_peak[4];
} SaffireTelemetry;

#define SAFFIRE_TELEMETRY_VERSION 2

#endif /* SAFFIRE_PROTOCOL_H */
