/*
 * Focusrite Saffire 6 USB (USB 1.1) Core Audio HAL AudioServerPlugIn
 *
 * Exposes the Saffire 6 USB 1.1 as a native macOS Core Audio device:
 *  - Input:  2 channels (Mic/Line/Inst 1-2), 24-bit over USB (Float32 HAL stream)
 *  - Output: 4 channels (Main 1-2 + Cue/Headphones 3-4), 24-bit over USB (Float32 HAL stream)
 *  - Sample Rates: 44100 Hz and 48000 Hz
 *  - Controls: Master Output Volume & Master Output Mute
 *
 * Real-time safety:
 *  - DoIOOperation and GetZeroTimeStamp never allocate memory, lock mutexes, or perform USB syscalls.
 *  - All USB isochronous I/O happens asynchronously on the dedicated IOKit CFRunLoop thread
 *    inside saffire_usb.c via lock-free SPSC ring buffers.
 */

#include "saffire_usb.h"

#include <CoreAudio/AudioServerPlugIn.h>
#include <CoreFoundation/CoreFoundation.h>
#include <mach/mach_time.h>
#include <os/log.h>

#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* Must match CFPlugInFactories UUID in Info.plist */
#define kSaffire6_FactoryUUID_Str "8B4E3C12-9F2A-4D7E-A6B1-3C8F52E09D41"

#define kDevice_Name              "Focusrite Saffire 6 USB"
#define kDevice_Manufacturer      "Focusrite (Community Driver)"
#define kDevice_UID               "com.community.saffire6usb.device"
#define kDevice_ModelUID          "com.community.saffire6usb.model"

/* Core Audio Object IDs */
enum {
    kObjectID_PlugIn               = kAudioObjectPlugInObject, /* 1 */
    kObjectID_Device               = 2,
    kObjectID_Stream_Input         = 3,
    kObjectID_Stream_Output        = 4,
    kObjectID_Volume_Output_Master = 5,
    kObjectID_Mute_Output_Master   = 6
};

/* Timing & buffer geometry */
#define kRingBufferFrameSize       16384U
#define kDevice_SafetyOffset       256U
#define kDevice_InputLatency       512U
#define kDevice_OutputLatency      768U

/* Software volume range (-60 dB .. 0 dB) */
#define kVolume_MinDB              (-60.0f)
#define kVolume_MaxDB              (0.0f)

/* Driver singleton state */
static os_log_t                       g_log = NULL;
static AudioServerPlugInHostRef       g_host = NULL;
static pthread_mutex_t                g_state_mutex = PTHREAD_MUTEX_INITIALIZER;
static UInt32                         g_plugin_ref_count = 0;

static SaffireUSBDevice              *g_usb_dev = NULL;
static Float64                        g_sample_rate = 48000.0;
static UInt32                         g_io_running_count = 0;
static _Atomic bool                   g_io_active = false;

static Float64                        g_host_ticks_per_frame = 0.0;
static UInt64                         g_anchor_host_time = 0;
static UInt64                         g_timestamp_seed = 1;

static bool                           g_input_stream_active = true;
static bool                           g_output_stream_active = true;

static _Atomic float                  g_volume_scalar = 1.0f;
static _Atomic bool                   g_mute = false;
static _Atomic float                  g_output_gain_linear = 1.0f;

static void update_linear_gain(void) {
    bool muted = atomic_load_explicit(&g_mute, memory_order_relaxed);
    if (muted) {
        atomic_store_explicit(&g_output_gain_linear, 0.0f, memory_order_release);
        return;
    }
    float scalar = atomic_load_explicit(&g_volume_scalar, memory_order_relaxed);
    if (scalar <= 0.0001f) {
        atomic_store_explicit(&g_output_gain_linear, 0.0f, memory_order_release);
        return;
    }
    float db = kVolume_MinDB + scalar * (kVolume_MaxDB - kVolume_MinDB);
    float lin = powf(10.0f, db / 20.0f);
    atomic_store_explicit(&g_output_gain_linear, lin, memory_order_release);
}

static void update_host_ticks_per_frame(Float64 sample_rate) {
    struct mach_timebase_info tb;
    mach_timebase_info(&tb);
    Float64 ticks_per_sec = 1e9 * (Float64)tb.denom / (Float64)tb.numer;
    g_host_ticks_per_frame = ticks_per_sec / sample_rate;
}

static AudioStreamBasicDescription make_stream_asbd(Float64 sample_rate, UInt32 channels) {
    AudioStreamBasicDescription asbd;
    memset(&asbd, 0, sizeof(asbd));
    asbd.mSampleRate       = sample_rate;
    asbd.mFormatID         = kAudioFormatLinearPCM;
    asbd.mFormatFlags      = kAudioFormatFlagIsFloat | kAudioFormatFlagsNativeEndian | kAudioFormatFlagIsPacked;
    asbd.mBitsPerChannel   = 32;
    asbd.mChannelsPerFrame = channels;
    asbd.mBytesPerFrame    = channels * sizeof(Float32);
    asbd.mFramesPerPacket  = 1;
    asbd.mBytesPerPacket   = asbd.mBytesPerFrame;
    return asbd;
}

static AudioStreamRangedDescription make_stream_ranged_desc(Float64 sample_rate, UInt32 channels) {
    AudioStreamRangedDescription desc;
    desc.mFormat = make_stream_asbd(sample_rate, channels);
    desc.mSampleRateRange.mMinimum = sample_rate;
    desc.mSampleRateRange.mMaximum = sample_rate;
    return desc;
}

/* Forward declaration of driver vtable */
static AudioServerPlugInDriverInterface g_driver_interface;
static AudioServerPlugInDriverInterface *g_driver_interface_ptr = &g_driver_interface;

/* ---------------- IUnknown / Lifecycle ---------------- */

static HRESULT Saffire_QueryInterface(void *inDriver, REFIID inUUID, LPVOID *outInterface) {
    if (!outInterface) {
        return E_POINTER;
    }

    CFUUIDRef req_uuid = CFUUIDCreateFromUUIDBytes(NULL, inUUID);
    if (CFEqual(req_uuid, IUnknownUUID) || CFEqual(req_uuid, kAudioServerPlugInDriverInterfaceUUID)) {
        CFRelease(req_uuid);
        pthread_mutex_lock(&g_state_mutex);
        g_plugin_ref_count++;
        pthread_mutex_unlock(&g_state_mutex);
        *outInterface = inDriver;
        return S_OK;
    }

    CFRelease(req_uuid);
    *outInterface = NULL;
    return E_NOINTERFACE;
}

static ULONG Saffire_AddRef(void *inDriver) {
    (void)inDriver;
    pthread_mutex_lock(&g_state_mutex);
    ULONG count = ++g_plugin_ref_count;
    pthread_mutex_unlock(&g_state_mutex);
    return count;
}

static ULONG Saffire_Release(void *inDriver) {
    (void)inDriver;
    pthread_mutex_lock(&g_state_mutex);
    ULONG count = (g_plugin_ref_count > 0) ? --g_plugin_ref_count : 0;
    pthread_mutex_unlock(&g_state_mutex);
    return count;
}

static OSStatus Saffire_Initialize(AudioServerPlugInDriverRef inDriver, AudioServerPlugInHostRef inHost) {
    (void)inDriver;
    pthread_mutex_lock(&g_state_mutex);
    if (!g_log) {
        g_log = os_log_create("com.community.saffire6usb", "hal");
    }
    g_host = inHost;
    update_host_ticks_per_frame(g_sample_rate);
    update_linear_gain();
    os_log_info(g_log, "Saffire 6 USB HAL plugin initialized (USB present: %{public}s)",
                saffire_usb_is_present() ? "yes" : "no");
    pthread_mutex_unlock(&g_state_mutex);
    return kAudioHardwareNoError;
}

static OSStatus Saffire_CreateDevice(AudioServerPlugInDriverRef inDriver,
                                     CFDictionaryRef inDescription,
                                     const AudioServerPlugInClientInfo *inClientInfo,
                                     AudioObjectID *outDeviceObjectID) {
    (void)inDriver; (void)inDescription; (void)inClientInfo; (void)outDeviceObjectID;
    return kAudioHardwareUnsupportedOperationError;
}

static OSStatus Saffire_DestroyDevice(AudioServerPlugInDriverRef inDriver, AudioObjectID inDeviceObjectID) {
    (void)inDriver; (void)inDeviceObjectID;
    return kAudioHardwareUnsupportedOperationError;
}

static OSStatus Saffire_AddDeviceClient(AudioServerPlugInDriverRef inDriver,
                                        AudioObjectID inDeviceObjectID,
                                        const AudioServerPlugInClientInfo *inClientInfo) {
    (void)inDriver; (void)inDeviceObjectID; (void)inClientInfo;
    return kAudioHardwareNoError;
}

static OSStatus Saffire_RemoveDeviceClient(AudioServerPlugInDriverRef inDriver,
                                           AudioObjectID inDeviceObjectID,
                                           const AudioServerPlugInClientInfo *inClientInfo) {
    (void)inDriver; (void)inDeviceObjectID; (void)inClientInfo;
    return kAudioHardwareNoError;
}

static OSStatus Saffire_PerformDeviceConfigurationChange(AudioServerPlugInDriverRef inDriver,
                                                         AudioObjectID inDeviceObjectID,
                                                         UInt64 inChangeAction,
                                                         void *inChangeInfo) {
    (void)inDriver; (void)inChangeInfo;
    if (inDeviceObjectID != kObjectID_Device) {
        return kAudioHardwareBadObjectError;
    }

    pthread_mutex_lock(&g_state_mutex);
    if (inChangeAction == SAFFIRE6_SR_44100 || inChangeAction == SAFFIRE6_SR_48000) {
        g_sample_rate = (Float64)inChangeAction;
        update_host_ticks_per_frame(g_sample_rate);
        g_timestamp_seed++;
        os_log_info(g_log, "Changed Saffire 6 sample rate to %.0f Hz", g_sample_rate);

        if (g_usb_dev && g_io_running_count > 0) {
            int err = saffire_usb_start(g_usb_dev, (uint32_t)inChangeAction);
            if (err != 0) {
                os_log_error(g_log, "Failed restarting USB at %.0f Hz: 0x%x", g_sample_rate, err);
            }
            g_anchor_host_time = mach_absolute_time();
        }
    }
    pthread_mutex_unlock(&g_state_mutex);
    return kAudioHardwareNoError;
}

static OSStatus Saffire_AbortDeviceConfigurationChange(AudioServerPlugInDriverRef inDriver,
                                                       AudioObjectID inDeviceObjectID,
                                                       UInt64 inChangeAction,
                                                       void *inChangeInfo) {
    (void)inDriver; (void)inDeviceObjectID; (void)inChangeAction; (void)inChangeInfo;
    return kAudioHardwareNoError;
}

/* ---------------- Property Dispatch ---------------- */

static Boolean has_property_plugin(const AudioObjectPropertyAddress *addr) {
    switch (addr->mSelector) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyManufacturer:
        case kAudioObjectPropertyOwnedObjects:
        case kAudioPlugInPropertyDeviceList:
        case kAudioPlugInPropertyTranslateUIDToDevice:
        case kAudioPlugInPropertyResourceBundle:
            return true;
        default:
            return false;
    }
}

static Boolean has_property_device(const AudioObjectPropertyAddress *addr) {
    switch (addr->mSelector) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyName:
        case kAudioObjectPropertyManufacturer:
        case kAudioObjectPropertyOwnedObjects:
        case kAudioDevicePropertyDeviceUID:
        case kAudioDevicePropertyModelUID:
        case kAudioDevicePropertyTransportType:
        case kAudioDevicePropertyRelatedDevices:
        case kAudioDevicePropertyClockDomain:
        case kAudioDevicePropertyDeviceIsAlive:
        case kAudioDevicePropertyDeviceIsRunning:
        case kAudioDevicePropertyDeviceCanBeDefaultDevice:
        case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
        case kAudioDevicePropertyLatency:
        case kAudioDevicePropertyStreams:
        case kAudioObjectPropertyControlList:
        case kAudioDevicePropertySafetyOffset:
        case kAudioDevicePropertyNominalSampleRate:
        case kAudioDevicePropertyAvailableNominalSampleRates:
        case kAudioDevicePropertyIsHidden:
        case kAudioDevicePropertyPreferredChannelsForStereo:
        case kAudioDevicePropertyPreferredChannelLayout:
        case kAudioDevicePropertyZeroTimeStampPeriod:
            return true;
        default:
            return false;
    }
}

static Boolean has_property_stream(const AudioObjectPropertyAddress *addr) {
    switch (addr->mSelector) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyName:
        case kAudioStreamPropertyIsActive:
        case kAudioStreamPropertyDirection:
        case kAudioStreamPropertyTerminalType:
        case kAudioStreamPropertyStartingChannel:
        case kAudioStreamPropertyLatency:
        case kAudioStreamPropertyVirtualFormat:
        case kAudioStreamPropertyPhysicalFormat:
        case kAudioStreamPropertyAvailableVirtualFormats:
        case kAudioStreamPropertyAvailablePhysicalFormats:
            return true;
        default:
            return false;
    }
}

static Boolean has_property_volume(const AudioObjectPropertyAddress *addr) {
    switch (addr->mSelector) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyOwnedObjects:
        case kAudioControlPropertyScope:
        case kAudioControlPropertyElement:
        case kAudioLevelControlPropertyScalarValue:
        case kAudioLevelControlPropertyDecibelValue:
        case kAudioLevelControlPropertyDecibelRange:
        case kAudioLevelControlPropertyConvertScalarToDecibels:
        case kAudioLevelControlPropertyConvertDecibelsToScalar:
            return true;
        default:
            return false;
    }
}

static Boolean has_property_mute(const AudioObjectPropertyAddress *addr) {
    switch (addr->mSelector) {
        case kAudioObjectPropertyBaseClass:
        case kAudioObjectPropertyClass:
        case kAudioObjectPropertyOwner:
        case kAudioObjectPropertyOwnedObjects:
        case kAudioControlPropertyScope:
        case kAudioControlPropertyElement:
        case kAudioBooleanControlPropertyValue:
            return true;
        default:
            return false;
    }
}

static Boolean Saffire_HasProperty(AudioServerPlugInDriverRef inDriver,
                                   AudioObjectID inObjectID,
                                   pid_t inClientProcessID,
                                   const AudioObjectPropertyAddress *inAddress) {
    (void)inDriver; (void)inClientProcessID;
    if (!inAddress) return false;

    switch (inObjectID) {
        case kObjectID_PlugIn:               return has_property_plugin(inAddress);
        case kObjectID_Device:               return has_property_device(inAddress);
        case kObjectID_Stream_Input:
        case kObjectID_Stream_Output:        return has_property_stream(inAddress);
        case kObjectID_Volume_Output_Master: return has_property_volume(inAddress);
        case kObjectID_Mute_Output_Master:   return has_property_mute(inAddress);
        default:                             return false;
    }
}

static OSStatus Saffire_IsPropertySettable(AudioServerPlugInDriverRef inDriver,
                                           AudioObjectID inObjectID,
                                           pid_t inClientProcessID,
                                           const AudioObjectPropertyAddress *inAddress,
                                           Boolean *outIsSettable) {
    (void)inDriver; (void)inClientProcessID;
    if (!inAddress || !outIsSettable) return kAudioHardwareIllegalOperationError;
    *outIsSettable = false;

    if (inObjectID == kObjectID_Device && inAddress->mSelector == kAudioDevicePropertyNominalSampleRate) {
        *outIsSettable = true;
    } else if (inObjectID == kObjectID_Stream_Input || inObjectID == kObjectID_Stream_Output) {
        if (inAddress->mSelector == kAudioStreamPropertyIsActive ||
            inAddress->mSelector == kAudioStreamPropertyVirtualFormat ||
            inAddress->mSelector == kAudioStreamPropertyPhysicalFormat) {
            *outIsSettable = true;
        }
    } else if (inObjectID == kObjectID_Volume_Output_Master) {
        if (inAddress->mSelector == kAudioLevelControlPropertyScalarValue ||
            inAddress->mSelector == kAudioLevelControlPropertyDecibelValue) {
            *outIsSettable = true;
        }
    } else if (inObjectID == kObjectID_Mute_Output_Master) {
        if (inAddress->mSelector == kAudioBooleanControlPropertyValue) {
            *outIsSettable = true;
        }
    }
    return kAudioHardwareNoError;
}

static OSStatus Saffire_GetPropertyDataSize(AudioServerPlugInDriverRef inDriver,
                                            AudioObjectID inObjectID,
                                            pid_t inClientProcessID,
                                            const AudioObjectPropertyAddress *inAddress,
                                            UInt32 inQualifierDataSize,
                                            const void *inQualifierData,
                                            UInt32 *outDataSize) {
    (void)inDriver; (void)inClientProcessID; (void)inQualifierDataSize; (void)inQualifierData;
    if (!inAddress || !outDataSize) return kAudioHardwareIllegalOperationError;

    switch (inObjectID) {
        case kObjectID_PlugIn:
            switch (inAddress->mSelector) {
                case kAudioObjectPropertyBaseClass:
                case kAudioObjectPropertyClass:         *outDataSize = sizeof(AudioClassID); return kAudioHardwareNoError;
                case kAudioObjectPropertyOwner:         *outDataSize = sizeof(AudioObjectID); return kAudioHardwareNoError;
                case kAudioObjectPropertyManufacturer:
                case kAudioPlugInPropertyResourceBundle:*outDataSize = sizeof(CFStringRef); return kAudioHardwareNoError;
                case kAudioObjectPropertyOwnedObjects:
                case kAudioPlugInPropertyDeviceList:    *outDataSize = sizeof(AudioObjectID); return kAudioHardwareNoError;
                case kAudioPlugInPropertyTranslateUIDToDevice: *outDataSize = sizeof(AudioObjectID); return kAudioHardwareNoError;
                default: return kAudioHardwareUnknownPropertyError;
            }

        case kObjectID_Device:
            switch (inAddress->mSelector) {
                case kAudioObjectPropertyBaseClass:
                case kAudioObjectPropertyClass:         *outDataSize = sizeof(AudioClassID); return kAudioHardwareNoError;
                case kAudioObjectPropertyOwner:         *outDataSize = sizeof(AudioObjectID); return kAudioHardwareNoError;
                case kAudioObjectPropertyName:
                case kAudioObjectPropertyManufacturer:
                case kAudioDevicePropertyDeviceUID:
                case kAudioDevicePropertyModelUID:      *outDataSize = sizeof(CFStringRef); return kAudioHardwareNoError;
                case kAudioDevicePropertyTransportType:
                case kAudioDevicePropertyClockDomain:
                case kAudioDevicePropertyDeviceIsAlive:
                case kAudioDevicePropertyDeviceIsRunning:
                case kAudioDevicePropertyDeviceCanBeDefaultDevice:
                case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
                case kAudioDevicePropertyLatency:
                case kAudioDevicePropertySafetyOffset:
                case kAudioDevicePropertyIsHidden:
                case kAudioDevicePropertyZeroTimeStampPeriod:
                                                        *outDataSize = sizeof(UInt32); return kAudioHardwareNoError;
                case kAudioDevicePropertyRelatedDevices:*outDataSize = sizeof(AudioObjectID); return kAudioHardwareNoError;
                case kAudioDevicePropertyNominalSampleRate: *outDataSize = sizeof(Float64); return kAudioHardwareNoError;
                case kAudioDevicePropertyAvailableNominalSampleRates:
                                                        *outDataSize = 2 * sizeof(AudioValueRange); return kAudioHardwareNoError;
                case kAudioDevicePropertyPreferredChannelsForStereo:
                                                        *outDataSize = 2 * sizeof(UInt32); return kAudioHardwareNoError;
                case kAudioDevicePropertyPreferredChannelLayout: {
                    UInt32 nch = (inAddress->mScope == kAudioObjectPropertyScopeInput)
                                     ? SAFFIRE6_IN_CHANNELS : SAFFIRE6_OUT_CHANNELS;
                    *outDataSize = offsetof(AudioChannelLayout, mChannelDescriptions) +
                                   nch * sizeof(AudioChannelDescription);
                    return kAudioHardwareNoError;
                }
                case kAudioDevicePropertyStreams:
                    if (inAddress->mScope == kAudioObjectPropertyScopeInput ||
                        inAddress->mScope == kAudioObjectPropertyScopeOutput) {
                        *outDataSize = sizeof(AudioObjectID);
                    } else if (inAddress->mScope == kAudioObjectPropertyScopeGlobal) {
                        *outDataSize = 2 * sizeof(AudioObjectID);
                    } else {
                        *outDataSize = 0;
                    }
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyControlList:
                    *outDataSize = 2 * sizeof(AudioObjectID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyOwnedObjects:
                    if (inAddress->mScope == kAudioObjectPropertyScopeInput) {
                        *outDataSize = sizeof(AudioObjectID);
                    } else if (inAddress->mScope == kAudioObjectPropertyScopeOutput) {
                        *outDataSize = 3 * sizeof(AudioObjectID);
                    } else {
                        *outDataSize = 4 * sizeof(AudioObjectID);
                    }
                    return kAudioHardwareNoError;
                default: return kAudioHardwareUnknownPropertyError;
            }

        case kObjectID_Stream_Input:
        case kObjectID_Stream_Output:
            switch (inAddress->mSelector) {
                case kAudioObjectPropertyBaseClass:
                case kAudioObjectPropertyClass:         *outDataSize = sizeof(AudioClassID); return kAudioHardwareNoError;
                case kAudioObjectPropertyOwner:         *outDataSize = sizeof(AudioObjectID); return kAudioHardwareNoError;
                case kAudioObjectPropertyName:          *outDataSize = sizeof(CFStringRef); return kAudioHardwareNoError;
                case kAudioStreamPropertyIsActive:
                case kAudioStreamPropertyDirection:
                case kAudioStreamPropertyTerminalType:
                case kAudioStreamPropertyStartingChannel:
                case kAudioStreamPropertyLatency:       *outDataSize = sizeof(UInt32); return kAudioHardwareNoError;
                case kAudioStreamPropertyVirtualFormat:
                case kAudioStreamPropertyPhysicalFormat:*outDataSize = sizeof(AudioStreamBasicDescription); return kAudioHardwareNoError;
                case kAudioStreamPropertyAvailableVirtualFormats:
                case kAudioStreamPropertyAvailablePhysicalFormats:
                                                        *outDataSize = 2 * sizeof(AudioStreamRangedDescription); return kAudioHardwareNoError;
                default: return kAudioHardwareUnknownPropertyError;
            }

        case kObjectID_Volume_Output_Master:
            switch (inAddress->mSelector) {
                case kAudioObjectPropertyBaseClass:
                case kAudioObjectPropertyClass:         *outDataSize = sizeof(AudioClassID); return kAudioHardwareNoError;
                case kAudioObjectPropertyOwner:         *outDataSize = sizeof(AudioObjectID); return kAudioHardwareNoError;
                case kAudioObjectPropertyOwnedObjects:  *outDataSize = 0; return kAudioHardwareNoError;
                case kAudioControlPropertyScope:        *outDataSize = sizeof(AudioObjectPropertyScope); return kAudioHardwareNoError;
                case kAudioControlPropertyElement:      *outDataSize = sizeof(AudioObjectPropertyElement); return kAudioHardwareNoError;
                case kAudioLevelControlPropertyScalarValue:
                case kAudioLevelControlPropertyDecibelValue:
                case kAudioLevelControlPropertyConvertScalarToDecibels:
                case kAudioLevelControlPropertyConvertDecibelsToScalar:
                                                        *outDataSize = sizeof(Float32); return kAudioHardwareNoError;
                case kAudioLevelControlPropertyDecibelRange:
                                                        *outDataSize = sizeof(AudioValueRange); return kAudioHardwareNoError;
                default: return kAudioHardwareUnknownPropertyError;
            }

        case kObjectID_Mute_Output_Master:
            switch (inAddress->mSelector) {
                case kAudioObjectPropertyBaseClass:
                case kAudioObjectPropertyClass:         *outDataSize = sizeof(AudioClassID); return kAudioHardwareNoError;
                case kAudioObjectPropertyOwner:         *outDataSize = sizeof(AudioObjectID); return kAudioHardwareNoError;
                case kAudioObjectPropertyOwnedObjects:  *outDataSize = 0; return kAudioHardwareNoError;
                case kAudioControlPropertyScope:        *outDataSize = sizeof(AudioObjectPropertyScope); return kAudioHardwareNoError;
                case kAudioControlPropertyElement:      *outDataSize = sizeof(AudioObjectPropertyElement); return kAudioHardwareNoError;
                case kAudioBooleanControlPropertyValue: *outDataSize = sizeof(UInt32); return kAudioHardwareNoError;
                default: return kAudioHardwareUnknownPropertyError;
            }

        default:
            return kAudioHardwareBadObjectError;
    }
}

static OSStatus Saffire_GetPropertyData(AudioServerPlugInDriverRef inDriver,
                                        AudioObjectID inObjectID,
                                        pid_t inClientProcessID,
                                        const AudioObjectPropertyAddress *inAddress,
                                        UInt32 inQualifierDataSize,
                                        const void *inQualifierData,
                                        UInt32 inDataSize,
                                        UInt32 *outDataSize,
                                        void *outData) {
    (void)inDriver; (void)inClientProcessID;
    if (!inAddress || !outDataSize || !outData) return kAudioHardwareIllegalOperationError;

    switch (inObjectID) {
        case kObjectID_PlugIn:
            switch (inAddress->mSelector) {
                case kAudioObjectPropertyBaseClass:
                    if (inDataSize < sizeof(AudioClassID)) return kAudioHardwareBadPropertySizeError;
                    *(AudioClassID *)outData = kAudioObjectClassID;
                    *outDataSize = sizeof(AudioClassID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyClass:
                    if (inDataSize < sizeof(AudioClassID)) return kAudioHardwareBadPropertySizeError;
                    *(AudioClassID *)outData = kAudioPlugInClassID;
                    *outDataSize = sizeof(AudioClassID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyOwner:
                    if (inDataSize < sizeof(AudioObjectID)) return kAudioHardwareBadPropertySizeError;
                    *(AudioObjectID *)outData = kAudioObjectUnknown;
                    *outDataSize = sizeof(AudioObjectID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyManufacturer:
                    if (inDataSize < sizeof(CFStringRef)) return kAudioHardwareBadPropertySizeError;
                    *(CFStringRef *)outData = CFSTR(kDevice_Manufacturer);
                    *outDataSize = sizeof(CFStringRef);
                    return kAudioHardwareNoError;
                case kAudioPlugInPropertyResourceBundle:
                    if (inDataSize < sizeof(CFStringRef)) return kAudioHardwareBadPropertySizeError;
                    *(CFStringRef *)outData = CFSTR("");
                    *outDataSize = sizeof(CFStringRef);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyOwnedObjects:
                case kAudioPlugInPropertyDeviceList:
                    if (inDataSize < sizeof(AudioObjectID)) { *outDataSize = 0; return kAudioHardwareNoError; }
                    *(AudioObjectID *)outData = kObjectID_Device;
                    *outDataSize = sizeof(AudioObjectID);
                    return kAudioHardwareNoError;
                case kAudioPlugInPropertyTranslateUIDToDevice:
                    if (inDataSize < sizeof(AudioObjectID)) return kAudioHardwareBadPropertySizeError;
                    if (inQualifierDataSize == sizeof(CFStringRef) && inQualifierData &&
                        CFEqual(*(const CFStringRef *)inQualifierData, CFSTR(kDevice_UID))) {
                        *(AudioObjectID *)outData = kObjectID_Device;
                    } else {
                        *(AudioObjectID *)outData = kAudioObjectUnknown;
                    }
                    *outDataSize = sizeof(AudioObjectID);
                    return kAudioHardwareNoError;
                default:
                    return kAudioHardwareUnknownPropertyError;
            }

        case kObjectID_Device:
            switch (inAddress->mSelector) {
                case kAudioObjectPropertyBaseClass:
                    *(AudioClassID *)outData = kAudioObjectClassID;
                    *outDataSize = sizeof(AudioClassID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyClass:
                    *(AudioClassID *)outData = kAudioDeviceClassID;
                    *outDataSize = sizeof(AudioClassID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyOwner:
                    *(AudioObjectID *)outData = kObjectID_PlugIn;
                    *outDataSize = sizeof(AudioObjectID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyName:
                    *(CFStringRef *)outData = CFSTR(kDevice_Name);
                    *outDataSize = sizeof(CFStringRef);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyManufacturer:
                    *(CFStringRef *)outData = CFSTR(kDevice_Manufacturer);
                    *outDataSize = sizeof(CFStringRef);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyDeviceUID:
                    *(CFStringRef *)outData = CFSTR(kDevice_UID);
                    *outDataSize = sizeof(CFStringRef);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyModelUID:
                    *(CFStringRef *)outData = CFSTR(kDevice_ModelUID);
                    *outDataSize = sizeof(CFStringRef);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyTransportType:
                    *(UInt32 *)outData = kAudioDeviceTransportTypeUSB;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyRelatedDevices:
                    *(AudioObjectID *)outData = kObjectID_Device;
                    *outDataSize = sizeof(AudioObjectID);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyClockDomain:
                    *(UInt32 *)outData = 0;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyDeviceIsAlive:
                    *(UInt32 *)outData = 1;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyDeviceIsRunning:
                    *(UInt32 *)outData = atomic_load_explicit(&g_io_active, memory_order_acquire) ? 1 : 0;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyDeviceCanBeDefaultDevice:
                case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
                    *(UInt32 *)outData = 1;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyLatency:
                    *(UInt32 *)outData = (inAddress->mScope == kAudioObjectPropertyScopeInput)
                                             ? kDevice_InputLatency : kDevice_OutputLatency;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertySafetyOffset:
                    *(UInt32 *)outData = kDevice_SafetyOffset;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyIsHidden:
                    *(UInt32 *)outData = 0;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyZeroTimeStampPeriod:
                    *(UInt32 *)outData = kRingBufferFrameSize;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyNominalSampleRate:
                    pthread_mutex_lock(&g_state_mutex);
                    *(Float64 *)outData = g_sample_rate;
                    pthread_mutex_unlock(&g_state_mutex);
                    *outDataSize = sizeof(Float64);
                    return kAudioHardwareNoError;
                case kAudioDevicePropertyAvailableNominalSampleRates: {
                    AudioValueRange ranges[2] = {
                        { 44100.0, 44100.0 },
                        { 48000.0, 48000.0 }
                    };
                    UInt32 copy = (inDataSize < sizeof(ranges)) ? inDataSize : (UInt32)sizeof(ranges);
                    memcpy(outData, ranges, copy);
                    *outDataSize = copy;
                    return kAudioHardwareNoError;
                }
                case kAudioDevicePropertyPreferredChannelsForStereo: {
                    if (inDataSize < 2 * sizeof(UInt32)) return kAudioHardwareBadPropertySizeError;
                    UInt32 *chs = (UInt32 *)outData;
                    chs[0] = 1;
                    chs[1] = 2;
                    *outDataSize = 2 * sizeof(UInt32);
                    return kAudioHardwareNoError;
                }
                case kAudioDevicePropertyPreferredChannelLayout: {
                    UInt32 nch = (inAddress->mScope == kAudioObjectPropertyScopeInput)
                                     ? SAFFIRE6_IN_CHANNELS : SAFFIRE6_OUT_CHANNELS;
                    UInt32 needed = offsetof(AudioChannelLayout, mChannelDescriptions) +
                                    nch * sizeof(AudioChannelDescription);
                    if (inDataSize < needed) return kAudioHardwareBadPropertySizeError;
                    AudioChannelLayout *layout = (AudioChannelLayout *)outData;
                    memset(layout, 0, needed);
                    layout->mChannelLayoutTag = kAudioChannelLayoutTag_UseChannelDescriptions;
                    layout->mNumberChannelDescriptions = nch;
                    for (UInt32 i = 0; i < nch; i++) {
                        layout->mChannelDescriptions[i].mChannelLabel = kAudioChannelLabel_Left + i;
                        layout->mChannelDescriptions[i].mChannelFlags = kAudioChannelFlags_AllOff;
                    }
                    *outDataSize = needed;
                    return kAudioHardwareNoError;
                }
                case kAudioDevicePropertyStreams: {
                    AudioObjectID ids[2];
                    UInt32 count = 0;
                    if (inAddress->mScope == kAudioObjectPropertyScopeInput) {
                        ids[count++] = kObjectID_Stream_Input;
                    } else if (inAddress->mScope == kAudioObjectPropertyScopeOutput) {
                        ids[count++] = kObjectID_Stream_Output;
                    } else if (inAddress->mScope == kAudioObjectPropertyScopeGlobal) {
                        ids[count++] = kObjectID_Stream_Input;
                        ids[count++] = kObjectID_Stream_Output;
                    }
                    UInt32 max_items = inDataSize / sizeof(AudioObjectID);
                    if (count > max_items) count = max_items;
                    memcpy(outData, ids, count * sizeof(AudioObjectID));
                    *outDataSize = count * sizeof(AudioObjectID);
                    return kAudioHardwareNoError;
                }
                case kAudioObjectPropertyControlList: {
                    AudioObjectID ids[2] = { kObjectID_Volume_Output_Master, kObjectID_Mute_Output_Master };
                    UInt32 count = inDataSize / sizeof(AudioObjectID);
                    if (count > 2) count = 2;
                    memcpy(outData, ids, count * sizeof(AudioObjectID));
                    *outDataSize = count * sizeof(AudioObjectID);
                    return kAudioHardwareNoError;
                }
                case kAudioObjectPropertyOwnedObjects: {
                    AudioObjectID ids[4];
                    UInt32 count = 0;
                    if (inAddress->mScope == kAudioObjectPropertyScopeInput) {
                        ids[count++] = kObjectID_Stream_Input;
                    } else if (inAddress->mScope == kAudioObjectPropertyScopeOutput) {
                        ids[count++] = kObjectID_Stream_Output;
                        ids[count++] = kObjectID_Volume_Output_Master;
                        ids[count++] = kObjectID_Mute_Output_Master;
                    } else {
                        ids[count++] = kObjectID_Stream_Input;
                        ids[count++] = kObjectID_Stream_Output;
                        ids[count++] = kObjectID_Volume_Output_Master;
                        ids[count++] = kObjectID_Mute_Output_Master;
                    }
                    UInt32 max_items = inDataSize / sizeof(AudioObjectID);
                    if (count > max_items) count = max_items;
                    memcpy(outData, ids, count * sizeof(AudioObjectID));
                    *outDataSize = count * sizeof(AudioObjectID);
                    return kAudioHardwareNoError;
                }
                default:
                    return kAudioHardwareUnknownPropertyError;
            }

        case kObjectID_Stream_Input:
        case kObjectID_Stream_Output: {
            bool is_input = (inObjectID == kObjectID_Stream_Input);
            UInt32 nch = is_input ? SAFFIRE6_IN_CHANNELS : SAFFIRE6_OUT_CHANNELS;
            switch (inAddress->mSelector) {
                case kAudioObjectPropertyBaseClass:
                    *(AudioClassID *)outData = kAudioObjectClassID;
                    *outDataSize = sizeof(AudioClassID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyClass:
                    *(AudioClassID *)outData = kAudioStreamClassID;
                    *outDataSize = sizeof(AudioClassID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyOwner:
                    *(AudioObjectID *)outData = kObjectID_Device;
                    *outDataSize = sizeof(AudioObjectID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyName:
                    *(CFStringRef *)outData = is_input ? CFSTR("Saffire 6 Input 1-2") : CFSTR("Saffire 6 Output 1-4");
                    *outDataSize = sizeof(CFStringRef);
                    return kAudioHardwareNoError;
                case kAudioStreamPropertyIsActive:
                    pthread_mutex_lock(&g_state_mutex);
                    *(UInt32 *)outData = (is_input ? g_input_stream_active : g_output_stream_active) ? 1 : 0;
                    pthread_mutex_unlock(&g_state_mutex);
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioStreamPropertyDirection:
                    *(UInt32 *)outData = is_input ? 1 : 0; /* 1 = Input, 0 = Output */
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioStreamPropertyTerminalType:
                    *(UInt32 *)outData = is_input ? kAudioStreamTerminalTypeMicrophone : kAudioStreamTerminalTypeSpeaker;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioStreamPropertyStartingChannel:
                    *(UInt32 *)outData = 1;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioStreamPropertyLatency:
                    *(UInt32 *)outData = 0;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                case kAudioStreamPropertyVirtualFormat:
                case kAudioStreamPropertyPhysicalFormat:
                    pthread_mutex_lock(&g_state_mutex);
                    *(AudioStreamBasicDescription *)outData = make_stream_asbd(g_sample_rate, nch);
                    pthread_mutex_unlock(&g_state_mutex);
                    *outDataSize = sizeof(AudioStreamBasicDescription);
                    return kAudioHardwareNoError;
                case kAudioStreamPropertyAvailableVirtualFormats:
                case kAudioStreamPropertyAvailablePhysicalFormats: {
                    AudioStreamRangedDescription descs[2] = {
                        make_stream_ranged_desc(44100.0, nch),
                        make_stream_ranged_desc(48000.0, nch)
                    };
                    UInt32 copy = (inDataSize < sizeof(descs)) ? inDataSize : (UInt32)sizeof(descs);
                    memcpy(outData, descs, copy);
                    *outDataSize = copy;
                    return kAudioHardwareNoError;
                }
                default:
                    return kAudioHardwareUnknownPropertyError;
            }
        }

        case kObjectID_Volume_Output_Master:
            switch (inAddress->mSelector) {
                case kAudioObjectPropertyBaseClass:
                    *(AudioClassID *)outData = kAudioLevelControlClassID;
                    *outDataSize = sizeof(AudioClassID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyClass:
                    *(AudioClassID *)outData = kAudioVolumeControlClassID;
                    *outDataSize = sizeof(AudioClassID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyOwner:
                    *(AudioObjectID *)outData = kObjectID_Device;
                    *outDataSize = sizeof(AudioObjectID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyOwnedObjects:
                    *outDataSize = 0;
                    return kAudioHardwareNoError;
                case kAudioControlPropertyScope:
                    *(AudioObjectPropertyScope *)outData = kAudioObjectPropertyScopeOutput;
                    *outDataSize = sizeof(AudioObjectPropertyScope);
                    return kAudioHardwareNoError;
                case kAudioControlPropertyElement:
                    *(AudioObjectPropertyElement *)outData = kAudioObjectPropertyElementMain;
                    *outDataSize = sizeof(AudioObjectPropertyElement);
                    return kAudioHardwareNoError;
                case kAudioLevelControlPropertyScalarValue:
                    *(Float32 *)outData = atomic_load_explicit(&g_volume_scalar, memory_order_relaxed);
                    *outDataSize = sizeof(Float32);
                    return kAudioHardwareNoError;
                case kAudioLevelControlPropertyDecibelValue: {
                    float s = atomic_load_explicit(&g_volume_scalar, memory_order_relaxed);
                    *(Float32 *)outData = kVolume_MinDB + s * (kVolume_MaxDB - kVolume_MinDB);
                    *outDataSize = sizeof(Float32);
                    return kAudioHardwareNoError;
                }
                case kAudioLevelControlPropertyDecibelRange: {
                    AudioValueRange r = { kVolume_MinDB, kVolume_MaxDB };
                    *(AudioValueRange *)outData = r;
                    *outDataSize = sizeof(AudioValueRange);
                    return kAudioHardwareNoError;
                }
                case kAudioLevelControlPropertyConvertScalarToDecibels: {
                    float s = *(Float32 *)outData;
                    if (s < 0.0f) s = 0.0f;
                    if (s > 1.0f) s = 1.0f;
                    *(Float32 *)outData = kVolume_MinDB + s * (kVolume_MaxDB - kVolume_MinDB);
                    *outDataSize = sizeof(Float32);
                    return kAudioHardwareNoError;
                }
                case kAudioLevelControlPropertyConvertDecibelsToScalar: {
                    float db = *(Float32 *)outData;
                    if (db < kVolume_MinDB) db = kVolume_MinDB;
                    if (db > kVolume_MaxDB) db = kVolume_MaxDB;
                    *(Float32 *)outData = (db - kVolume_MinDB) / (kVolume_MaxDB - kVolume_MinDB);
                    *outDataSize = sizeof(Float32);
                    return kAudioHardwareNoError;
                }
                default:
                    return kAudioHardwareUnknownPropertyError;
            }

        case kObjectID_Mute_Output_Master:
            switch (inAddress->mSelector) {
                case kAudioObjectPropertyBaseClass:
                    *(AudioClassID *)outData = kAudioBooleanControlClassID;
                    *outDataSize = sizeof(AudioClassID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyClass:
                    *(AudioClassID *)outData = kAudioMuteControlClassID;
                    *outDataSize = sizeof(AudioClassID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyOwner:
                    *(AudioObjectID *)outData = kObjectID_Device;
                    *outDataSize = sizeof(AudioObjectID);
                    return kAudioHardwareNoError;
                case kAudioObjectPropertyOwnedObjects:
                    *outDataSize = 0;
                    return kAudioHardwareNoError;
                case kAudioControlPropertyScope:
                    *(AudioObjectPropertyScope *)outData = kAudioObjectPropertyScopeOutput;
                    *outDataSize = sizeof(AudioObjectPropertyScope);
                    return kAudioHardwareNoError;
                case kAudioControlPropertyElement:
                    *(AudioObjectPropertyElement *)outData = kAudioObjectPropertyElementMain;
                    *outDataSize = sizeof(AudioObjectPropertyElement);
                    return kAudioHardwareNoError;
                case kAudioBooleanControlPropertyValue:
                    *(UInt32 *)outData = atomic_load_explicit(&g_mute, memory_order_relaxed) ? 1 : 0;
                    *outDataSize = sizeof(UInt32);
                    return kAudioHardwareNoError;
                default:
                    return kAudioHardwareUnknownPropertyError;
            }

        default:
            return kAudioHardwareBadObjectError;
    }
}

static OSStatus Saffire_SetPropertyData(AudioServerPlugInDriverRef inDriver,
                                        AudioObjectID inObjectID,
                                        pid_t inClientProcessID,
                                        const AudioObjectPropertyAddress *inAddress,
                                        UInt32 inQualifierDataSize,
                                        const void *inQualifierData,
                                        UInt32 inDataSize,
                                        const void *inData) {
    (void)inClientProcessID; (void)inQualifierDataSize; (void)inQualifierData;
    if (!inAddress || !inData) return kAudioHardwareIllegalOperationError;

    if (inObjectID == kObjectID_Device && inAddress->mSelector == kAudioDevicePropertyNominalSampleRate) {
        if (inDataSize != sizeof(Float64)) return kAudioHardwareBadPropertySizeError;
        Float64 new_sr = *(const Float64 *)inData;
        if (new_sr != 44100.0 && new_sr != 48000.0) {
            return kAudioDeviceUnsupportedFormatError;
        }
        if (g_host) {
            g_host->RequestDeviceConfigurationChange(g_host, kObjectID_Device, (UInt64)new_sr, NULL);
        } else {
            Saffire_PerformDeviceConfigurationChange(inDriver, kObjectID_Device, (UInt64)new_sr, NULL);
        }
        return kAudioHardwareNoError;
    }

    if (inObjectID == kObjectID_Stream_Input || inObjectID == kObjectID_Stream_Output) {
        if (inAddress->mSelector == kAudioStreamPropertyIsActive) {
            if (inDataSize != sizeof(UInt32)) return kAudioHardwareBadPropertySizeError;
            pthread_mutex_lock(&g_state_mutex);
            if (inObjectID == kObjectID_Stream_Input) {
                g_input_stream_active = (*(const UInt32 *)inData != 0);
            } else {
                g_output_stream_active = (*(const UInt32 *)inData != 0);
            }
            pthread_mutex_unlock(&g_state_mutex);
            return kAudioHardwareNoError;
        }
        if (inAddress->mSelector == kAudioStreamPropertyVirtualFormat ||
            inAddress->mSelector == kAudioStreamPropertyPhysicalFormat) {
            if (inDataSize != sizeof(AudioStreamBasicDescription)) return kAudioHardwareBadPropertySizeError;
            const AudioStreamBasicDescription *asbd = (const AudioStreamBasicDescription *)inData;
            UInt32 expected_ch = (inObjectID == kObjectID_Stream_Input) ? SAFFIRE6_IN_CHANNELS : SAFFIRE6_OUT_CHANNELS;
            if ((asbd->mSampleRate != 44100.0 && asbd->mSampleRate != 48000.0) ||
                asbd->mChannelsPerFrame != expected_ch ||
                asbd->mFormatID != kAudioFormatLinearPCM) {
                return kAudioDeviceUnsupportedFormatError;
            }
            if (asbd->mSampleRate != g_sample_rate && g_host) {
                g_host->RequestDeviceConfigurationChange(g_host, kObjectID_Device, (UInt64)asbd->mSampleRate, NULL);
            }
            return kAudioHardwareNoError;
        }
    }

    if (inObjectID == kObjectID_Volume_Output_Master) {
        if (inDataSize != sizeof(Float32)) return kAudioHardwareBadPropertySizeError;
        float scalar = 1.0f;
        if (inAddress->mSelector == kAudioLevelControlPropertyScalarValue) {
            scalar = *(const Float32 *)inData;
        } else if (inAddress->mSelector == kAudioLevelControlPropertyDecibelValue) {
            float db = *(const Float32 *)inData;
            scalar = (db - kVolume_MinDB) / (kVolume_MaxDB - kVolume_MinDB);
        } else {
            return kAudioHardwareUnknownPropertyError;
        }
        if (scalar < 0.0f) scalar = 0.0f;
        if (scalar > 1.0f) scalar = 1.0f;
        atomic_store_explicit(&g_volume_scalar, scalar, memory_order_relaxed);
        update_linear_gain();
        return kAudioHardwareNoError;
    }

    if (inObjectID == kObjectID_Mute_Output_Master &&
        inAddress->mSelector == kAudioBooleanControlPropertyValue) {
        if (inDataSize != sizeof(UInt32)) return kAudioHardwareBadPropertySizeError;
        atomic_store_explicit(&g_mute, (*(const UInt32 *)inData != 0), memory_order_relaxed);
        update_linear_gain();
        return kAudioHardwareNoError;
    }

    return kAudioHardwareUnknownPropertyError;
}

/* ---------------- I/O Lifecycle & Real-Time Audio Path ---------------- */

static OSStatus Saffire_StartIO(AudioServerPlugInDriverRef inDriver,
                                AudioObjectID inDeviceObjectID,
                                UInt32 inClientID) {
    (void)inDriver; (void)inClientID;
    if (inDeviceObjectID != kObjectID_Device) {
        return kAudioHardwareBadObjectError;
    }

    pthread_mutex_lock(&g_state_mutex);
    if (g_io_running_count == 0) {
        int err = 0;
        if (!g_usb_dev) {
            g_usb_dev = saffire_usb_open(&err);
            if (!g_usb_dev) {
                os_log_error(g_log, "saffire_usb_open failed: 0x%x (check connection or coreaudiod USB sandbox)", err);
                pthread_mutex_unlock(&g_state_mutex);
                return kAudioHardwareNotRunningError;
            }
        }

        err = saffire_usb_start(g_usb_dev, (uint32_t)g_sample_rate);
        if (err != 0) {
            os_log_error(g_log, "saffire_usb_start failed at %.0f Hz: 0x%x", g_sample_rate, err);
            saffire_usb_close(g_usb_dev);
            g_usb_dev = NULL;
            pthread_mutex_unlock(&g_state_mutex);
            return kAudioHardwareNotRunningError;
        }

        g_anchor_host_time = mach_absolute_time();
        g_timestamp_seed++;
        atomic_store_explicit(&g_io_active, true, memory_order_release);
        os_log_info(g_log, "Saffire 6 USB streaming started at %.0f Hz", g_sample_rate);
    }
    g_io_running_count++;
    pthread_mutex_unlock(&g_state_mutex);
    return kAudioHardwareNoError;
}

static OSStatus Saffire_StopIO(AudioServerPlugInDriverRef inDriver,
                               AudioObjectID inDeviceObjectID,
                               UInt32 inClientID) {
    (void)inDriver; (void)inClientID;
    if (inDeviceObjectID != kObjectID_Device) {
        return kAudioHardwareBadObjectError;
    }

    pthread_mutex_lock(&g_state_mutex);
    if (g_io_running_count > 0) {
        g_io_running_count--;
        if (g_io_running_count == 0) {
            atomic_store_explicit(&g_io_active, false, memory_order_release);
            if (g_usb_dev) {
                saffire_usb_close(g_usb_dev);
                g_usb_dev = NULL;
            }
            os_log_info(g_log, "Saffire 6 USB streaming stopped");
        }
    }
    pthread_mutex_unlock(&g_state_mutex);
    return kAudioHardwareNoError;
}

static OSStatus Saffire_GetZeroTimeStamp(AudioServerPlugInDriverRef inDriver,
                                         AudioObjectID inDeviceObjectID,
                                         UInt32 inClientID,
                                         Float64 *outSampleTime,
                                         UInt64 *outHostTime,
                                         UInt64 *outSeed) {
    (void)inDriver; (void)inClientID;
    if (inDeviceObjectID != kObjectID_Device) {
        return kAudioHardwareBadObjectError;
    }

    UInt64 now = mach_absolute_time();
    Float64 ticks_per_cycle = g_host_ticks_per_frame * (Float64)kRingBufferFrameSize;
    UInt64 elapsed = (now >= g_anchor_host_time) ? (now - g_anchor_host_time) : 0;
    UInt64 cycles = (ticks_per_cycle > 0.0) ? (UInt64)((Float64)elapsed / ticks_per_cycle) : 0;

    *outSampleTime = (Float64)(cycles * kRingBufferFrameSize);
    *outHostTime   = g_anchor_host_time + (UInt64)((Float64)cycles * ticks_per_cycle);
    *outSeed       = g_timestamp_seed;
    return kAudioHardwareNoError;
}

static OSStatus Saffire_WillDoIOOperation(AudioServerPlugInDriverRef inDriver,
                                          AudioObjectID inDeviceObjectID,
                                          UInt32 inClientID,
                                          UInt32 inOperationID,
                                          Boolean *outWillDo,
                                          Boolean *outWillDoInPlace) {
    (void)inDriver; (void)inClientID;
    if (inDeviceObjectID != kObjectID_Device) {
        return kAudioHardwareBadObjectError;
    }

    bool will_do = (inOperationID == kAudioServerPlugInIOOperationReadInput ||
                    inOperationID == kAudioServerPlugInIOOperationWriteMix);
    if (outWillDo)        *outWillDo = will_do;
    if (outWillDoInPlace) *outWillDoInPlace = true;
    return kAudioHardwareNoError;
}

static OSStatus Saffire_BeginIOOperation(AudioServerPlugInDriverRef inDriver,
                                         AudioObjectID inDeviceObjectID,
                                         UInt32 inClientID,
                                         UInt32 inOperationID,
                                         UInt32 inIOBufferFrameSize,
                                         const AudioServerPlugInIOCycleInfo *inIOCycleInfo) {
    (void)inDriver; (void)inDeviceObjectID; (void)inClientID;
    (void)inOperationID; (void)inIOBufferFrameSize; (void)inIOCycleInfo;
    return kAudioHardwareNoError;
}

static OSStatus Saffire_DoIOOperation(AudioServerPlugInDriverRef inDriver,
                                      AudioObjectID inDeviceObjectID,
                                      AudioObjectID inStreamObjectID,
                                      UInt32 inClientID,
                                      UInt32 inOperationID,
                                      UInt32 inIOBufferFrameSize,
                                      const AudioServerPlugInIOCycleInfo *inIOCycleInfo,
                                      void *ioMainBuffer,
                                      void *ioSecondaryBuffer) {
    (void)inDriver; (void)inStreamObjectID; (void)inClientID;
    (void)inIOCycleInfo; (void)ioSecondaryBuffer;

    if (inDeviceObjectID != kObjectID_Device || !ioMainBuffer || inIOBufferFrameSize == 0) {
        return kAudioHardwareNoError;
    }

    if (!atomic_load_explicit(&g_io_active, memory_order_acquire) || !g_usb_dev) {
        if (inOperationID == kAudioServerPlugInIOOperationReadInput) {
            memset(ioMainBuffer, 0, inIOBufferFrameSize * SAFFIRE6_IN_CHANNELS * sizeof(Float32));
        }
        return kAudioHardwareNoError;
    }

    if (inOperationID == kAudioServerPlugInIOOperationReadInput) {
        Float32 *dst = (Float32 *)ioMainBuffer;
        uint32_t got = saffire_usb_read_input(g_usb_dev, dst, inIOBufferFrameSize);
        if (got < inIOBufferFrameSize) {
            memset(dst + got * SAFFIRE6_IN_CHANNELS, 0,
                   (inIOBufferFrameSize - got) * SAFFIRE6_IN_CHANNELS * sizeof(Float32));
        }
    } else if (inOperationID == kAudioServerPlugInIOOperationWriteMix) {
        Float32 *src = (Float32 *)ioMainBuffer;
        float gain = atomic_load_explicit(&g_output_gain_linear, memory_order_acquire);

        if (gain == 1.0f) {
            saffire_usb_write_output(g_usb_dev, src, inIOBufferFrameSize);
        } else {
            /* Apply master gain/mute in small stack chunks (lock-free, no heap alloc) */
            Float32 tmp[256 * SAFFIRE6_OUT_CHANNELS];
            uint32_t remaining = inIOBufferFrameSize;
            uint32_t offset = 0;
            while (remaining > 0) {
                uint32_t chunk = (remaining > 256) ? 256 : remaining;
                uint32_t total_samples = chunk * SAFFIRE6_OUT_CHANNELS;
                for (uint32_t i = 0; i < total_samples; i++) {
                    tmp[i] = src[offset * SAFFIRE6_OUT_CHANNELS + i] * gain;
                }
                saffire_usb_write_output(g_usb_dev, tmp, chunk);
                offset += chunk;
                remaining -= chunk;
            }
        }
    }

    return kAudioHardwareNoError;
}

static OSStatus Saffire_EndIOOperation(AudioServerPlugInDriverRef inDriver,
                                       AudioObjectID inDeviceObjectID,
                                       UInt32 inClientID,
                                       UInt32 inOperationID,
                                       UInt32 inIOBufferFrameSize,
                                       const AudioServerPlugInIOCycleInfo *inIOCycleInfo) {
    (void)inDriver; (void)inDeviceObjectID; (void)inClientID;
    (void)inOperationID; (void)inIOBufferFrameSize; (void)inIOCycleInfo;
    return kAudioHardwareNoError;
}

/* ---------------- Driver VTable & CFPlugIn Factory ---------------- */

static AudioServerPlugInDriverInterface g_driver_interface = {
    NULL,
    Saffire_QueryInterface,
    Saffire_AddRef,
    Saffire_Release,
    Saffire_Initialize,
    Saffire_CreateDevice,
    Saffire_DestroyDevice,
    Saffire_AddDeviceClient,
    Saffire_RemoveDeviceClient,
    Saffire_PerformDeviceConfigurationChange,
    Saffire_AbortDeviceConfigurationChange,
    Saffire_HasProperty,
    Saffire_IsPropertySettable,
    Saffire_GetPropertyDataSize,
    Saffire_GetPropertyData,
    Saffire_SetPropertyData,
    Saffire_StartIO,
    Saffire_StopIO,
    Saffire_GetZeroTimeStamp,
    Saffire_WillDoIOOperation,
    Saffire_BeginIOOperation,
    Saffire_DoIOOperation,
    Saffire_EndIOOperation
};

__attribute__((visibility("default")))
void *Saffire6_Create(CFAllocatorRef inAllocator, CFUUIDRef inRequestedTypeUUID) {
    (void)inAllocator;
    if (CFEqual(inRequestedTypeUUID, kAudioServerPlugInTypeUUID)) {
        Saffire_AddRef(&g_driver_interface_ptr);
        return &g_driver_interface_ptr;
    }
    return NULL;
}
