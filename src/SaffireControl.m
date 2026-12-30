/*
 * Saffire 6 Control.app — Native macOS Menu Bar Studio Control & CoreMIDI Bridge (v0.2.0)
 *
 * Features:
 *  - Native CoreMIDI <-> USB Interface 1 (5-pin DIN MIDI IN & OUT) bridge
 *  - Live IN/OUT peak meters & USB buffer / clock-drift telemetry (updates live in menu)
 *  - 1-click Sample Rate switcher (44.1 kHz / 48 kHz)
 *  - Output Routing: Mirror 1-2 -> 3-4 | Discrete 4ch (DAW/DJ) | Mono Check (L+R)
 *  - Input Mode: Stereo | Mic Mono Ch1 -> L+R (Zoom/OBS) | Mic Mono Ch2 | Sum Mono
 *  - Real-time Studio DSP: 80 Hz HPF Low-Cut, Ch2 Phase Invert, Soft-Clip Limiter, +0..+18 dB Trim
 *  - 1-click Set as Default Input & Output + Launch at Login toggle
 */

#import <Cocoa/Cocoa.h>
#import <CoreAudio/CoreAudio.h>
#include <math.h>
#include "saffire_midi.h"
#include "saffire_protocol.h"

#define LAUNCH_AGENT_LABEL "com.community.saffire6control"

static AudioDeviceID findSaffireDeviceID(void) {
    AudioObjectPropertyAddress addr = {
        kAudioHardwarePropertyDevices,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    UInt32 size = 0;
    if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject, &addr, 0, NULL, &size) != noErr || size == 0) {
        return kAudioObjectUnknown;
    }

    UInt32 count = size / sizeof(AudioDeviceID);
    AudioDeviceID *devs = (AudioDeviceID *)malloc(size);
    if (!devs) return kAudioObjectUnknown;

    AudioDeviceID found = kAudioObjectUnknown;
    if (AudioObjectGetPropertyData(kAudioObjectSystemObject, &addr, 0, NULL, &size, devs) == noErr) {
        for (UInt32 i = 0; i < count; i++) {
            CFStringRef uid = NULL;
            UInt32 uidSize = sizeof(uid);
            AudioObjectPropertyAddress uidAddr = {
                kAudioDevicePropertyDeviceUID,
                kAudioObjectPropertyScopeGlobal,
                kAudioObjectPropertyElementMain
            };
            if (AudioObjectGetPropertyData(devs[i], &uidAddr, 0, NULL, &uidSize, &uid) == noErr && uid) {
                if (CFEqual(uid, CFSTR(SAFFIRE_DEVICE_UID))) {
                    found = devs[i];
                }
                CFRelease(uid);
                if (found != kAudioObjectUnknown) break;
            }
        }
    }
    free(devs);
    return found;
}

static BOOL getU32Prop(AudioDeviceID dev, AudioObjectPropertySelector sel, UInt32 *outVal) {
    if (dev == kAudioObjectUnknown) return NO;
    AudioObjectPropertyAddress addr = { sel, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain };
    UInt32 size = sizeof(UInt32);
    return AudioObjectGetPropertyData(dev, &addr, 0, NULL, &size, outVal) == noErr;
}

static BOOL setU32Prop(AudioDeviceID dev, AudioObjectPropertySelector sel, UInt32 val) {
    if (dev == kAudioObjectUnknown) return NO;
    AudioObjectPropertyAddress addr = { sel, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain };
    return AudioObjectSetPropertyData(dev, &addr, 0, NULL, sizeof(UInt32), &val) == noErr;
}

static BOOL getF32Prop(AudioDeviceID dev, AudioObjectPropertySelector sel, Float32 *outVal) {
    if (dev == kAudioObjectUnknown) return NO;
    AudioObjectPropertyAddress addr = { sel, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain };
    UInt32 size = sizeof(Float32);
    return AudioObjectGetPropertyData(dev, &addr, 0, NULL, &size, outVal) == noErr;
}

static BOOL setF32Prop(AudioDeviceID dev, AudioObjectPropertySelector sel, Float32 val) {
    if (dev == kAudioObjectUnknown) return NO;
    AudioObjectPropertyAddress addr = { sel, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain };
    return AudioObjectSetPropertyData(dev, &addr, 0, NULL, sizeof(Float32), &val) == noErr;
}

static NSString *formatMeterBar(float peak) {
    if (peak < 0.0001f) {
        return @"[········] -∞ dB";
    }
    float db = 20.0f * log10f(peak);
    if (db < -48.0f) db = -48.0f;
    if (db > 0.0f) db = 0.0f;
    int filled = (int)lroundf(((db + 48.0f) / 48.0f) * 8.0f);
    if (filled < 0) filled = 0;
    if (filled > 8) filled = 8;

    NSMutableString *bar = [NSMutableString stringWithString:@"["];
    for (int i = 0; i < 8; i++) {
        [bar appendString:(i < filled ? @"█" : @"·")];
    }
    [bar appendFormat:@"] %+3.0f dB", db];
    return bar;
}

@interface SaffireAppDelegate : NSObject <NSApplicationDelegate, NSMenuDelegate>
@property (strong) NSStatusItem *statusItem;
@property (strong) NSMenu *menu;
@property (strong) NSMenuItem *statusHeaderItem;
@property (strong) NSMenuItem *meterInItem;
@property (strong) NSMenuItem *meterOutItem;
@property (strong) NSMenuItem *midiStatusItem;
@property (strong) NSMenuItem *telemetryItem;

@property (strong) NSMenuItem *sr44Item;
@property (strong) NSMenuItem *sr48Item;

@property (strong) NSMenuItem *rtMirrorItem;
@property (strong) NSMenuItem *rtDiscreteItem;
@property (strong) NSMenuItem *rtMonoItem;

@property (strong) NSMenuItem *inStereoItem;
@property (strong) NSMenuItem *inMono1Item;
@property (strong) NSMenuItem *inMono2Item;
@property (strong) NSMenuItem *inSumItem;

@property (strong) NSMenuItem *hpfItem;
@property (strong) NSMenuItem *phase2Item;
@property (strong) NSMenuItem *limiterItem;
@property (strong) NSArray<NSMenuItem *> *gainItems;
@property (strong) NSMenuItem *loginItem;

@property (strong) NSTimer *pollTimer;
@property (assign) BOOL menuOpen;
@property (assign) SaffireMIDIBridge *midiBridge;
@end

@implementation SaffireAppDelegate

- (NSString *)launchAgentPath {
    return [NSHomeDirectory() stringByAppendingPathComponent:
            @"Library/LaunchAgents/" @LAUNCH_AGENT_LABEL @".plist"];
}

- (BOOL)isLaunchAtLoginEnabled {
    return [[NSFileManager defaultManager] fileExistsAtPath:[self launchAgentPath]];
}

- (void)applicationDidFinishLaunching:(NSNotification *)notification {
    (void)notification;

    /* Start CoreMIDI <-> USB Interface 1 bridge */
    self.midiBridge = saffire_midi_start();

    self.statusItem = [[NSStatusBar systemStatusBar] statusItemWithLength:NSVariableStatusItemLength];
    self.statusItem.button.title = @"S6 ○";
    self.statusItem.button.font = [NSFont monospacedSystemFontOfSize:12.0 weight:NSFontWeightSemibold];

    self.menu = [[NSMenu alloc] init];
    self.menu.delegate = self;
    self.menu.autoenablesItems = NO;

    NSFont *monoSmall = [NSFont monospacedSystemFontOfSize:11.0 weight:NSFontWeightRegular];

    self.statusHeaderItem = [[NSMenuItem alloc] initWithTitle:@"Focusrite Saffire 6 USB — Buscando..." action:nil keyEquivalent:@""];
    self.statusHeaderItem.enabled = NO;
    [self.menu addItem:self.statusHeaderItem];

    self.meterInItem = [[NSMenuItem alloc] initWithTitle:@"IN1 [········]   IN2 [········]" action:nil keyEquivalent:@""];
    self.meterInItem.enabled = NO;
    self.meterInItem.attributedTitle = [[NSAttributedString alloc] initWithString:self.meterInItem.title
                                                                       attributes:@{NSFontAttributeName: monoSmall}];
    [self.menu addItem:self.meterInItem];

    self.meterOutItem = [[NSMenuItem alloc] initWithTitle:@"OUT [········]" action:nil keyEquivalent:@""];
    self.meterOutItem.enabled = NO;
    self.meterOutItem.attributedTitle = [[NSAttributedString alloc] initWithString:self.meterOutItem.title
                                                                        attributes:@{NSFontAttributeName: monoSmall}];
    [self.menu addItem:self.meterOutItem];

    self.midiStatusItem = [[NSMenuItem alloc] initWithTitle:@"MIDI DIN: Esperando..." action:nil keyEquivalent:@""];
    self.midiStatusItem.enabled = NO;
    self.midiStatusItem.attributedTitle = [[NSAttributedString alloc] initWithString:self.midiStatusItem.title
                                                                          attributes:@{NSFontAttributeName: monoSmall}];
    [self.menu addItem:self.midiStatusItem];

    self.telemetryItem = [[NSMenuItem alloc] initWithTitle:@"USB: Inactivo" action:nil keyEquivalent:@""];
    self.telemetryItem.enabled = NO;
    self.telemetryItem.attributedTitle = [[NSAttributedString alloc] initWithString:self.telemetryItem.title
                                                                         attributes:@{NSFontAttributeName: monoSmall}];
    [self.menu addItem:self.telemetryItem];

    [self.menu addItem:[NSMenuItem separatorItem]];

    NSMenuItem *setDef = [[NSMenuItem alloc] initWithTitle:@"Usar como dispositivo predeterminado"
                                                    action:@selector(onSetDefaultDevice:)
                                             keyEquivalent:@""];
    setDef.target = self;
    [self.menu addItem:setDef];

    [self.menu addItem:[NSMenuItem separatorItem]];

    /* Sample Rate */
    NSMenuItem *srHeader = [[NSMenuItem alloc] initWithTitle:@"Frecuencia de muestreo" action:nil keyEquivalent:@""];
    srHeader.enabled = NO;
    [self.menu addItem:srHeader];

    self.sr44Item = [[NSMenuItem alloc] initWithTitle:@"  44.1 kHz (CD / Música)" action:@selector(onSelectSampleRate:) keyEquivalent:@""];
    self.sr44Item.tag = 44100;
    self.sr44Item.target = self;
    [self.menu addItem:self.sr44Item];

    self.sr48Item = [[NSMenuItem alloc] initWithTitle:@"  48.0 kHz (Video / Estudio)" action:@selector(onSelectSampleRate:) keyEquivalent:@""];
    self.sr48Item.tag = 48000;
    self.sr48Item.target = self;
    [self.menu addItem:self.sr48Item];

    [self.menu addItem:[NSMenuItem separatorItem]];

    /* Output Routing */
    NSMenuItem *rtHeader = [[NSMenuItem alloc] initWithTitle:@"Ruteo de salidas (4 canales)" action:nil keyEquivalent:@""];
    rtHeader.enabled = NO;
    [self.menu addItem:rtHeader];

    self.rtMirrorItem = [[NSMenuItem alloc] initWithTitle:@"  Espejo 1-2 → 3-4 (Audífonos y Monitores)"
                                                   action:@selector(onSelectRouting:) keyEquivalent:@""];
    self.rtMirrorItem.tag = SAFFIRE_OUT_MIRROR_12_34;
    self.rtMirrorItem.target = self;
    [self.menu addItem:self.rtMirrorItem];

    self.rtDiscreteItem = [[NSMenuItem alloc] initWithTitle:@"  4 canales independientes (DAW / DJ Cue)"
                                                     action:@selector(onSelectRouting:) keyEquivalent:@""];
    self.rtDiscreteItem.tag = SAFFIRE_OUT_DISCRETE_4CH;
    self.rtDiscreteItem.target = self;
    [self.menu addItem:self.rtDiscreteItem];

    self.rtMonoItem = [[NSMenuItem alloc] initWithTitle:@"  Mono Check (Suma L+R en salidas)"
                                                 action:@selector(onSelectRouting:) keyEquivalent:@""];
    self.rtMonoItem.tag = SAFFIRE_OUT_MONO_CHECK;
    self.rtMonoItem.target = self;
    [self.menu addItem:self.rtMonoItem];

    [self.menu addItem:[NSMenuItem separatorItem]];

    /* Input Routing */
    NSMenuItem *inHeader = [[NSMenuItem alloc] initWithTitle:@"Modo de entrada (Mic / Instrumento)" action:nil keyEquivalent:@""];
    inHeader.enabled = NO;
    [self.menu addItem:inHeader];

    self.inStereoItem = [[NSMenuItem alloc] initWithTitle:@"  Estéreo (In 1 = L, In 2 = R)"
                                                   action:@selector(onSelectInputMode:) keyEquivalent:@""];
    self.inStereoItem.tag = SAFFIRE_IN_STEREO;
    self.inStereoItem.target = self;
    [self.menu addItem:self.inStereoItem];

    self.inMono1Item = [[NSMenuItem alloc] initWithTitle:@"  Mic Mono Canal 1 → L+R (Zoom / OBS / Discord)"
                                                  action:@selector(onSelectInputMode:) keyEquivalent:@""];
    self.inMono1Item.tag = SAFFIRE_IN_MONO_CH1;
    self.inMono1Item.target = self;
    [self.menu addItem:self.inMono1Item];

    self.inMono2Item = [[NSMenuItem alloc] initWithTitle:@"  Mic Mono Canal 2 → L+R"
                                                  action:@selector(onSelectInputMode:) keyEquivalent:@""];
    self.inMono2Item.tag = SAFFIRE_IN_MONO_CH2;
    self.inMono2Item.target = self;
    [self.menu addItem:self.inMono2Item];

    self.inSumItem = [[NSMenuItem alloc] initWithTitle:@"  Suma Mono (In 1 + In 2 → L+R)"
                                                action:@selector(onSelectInputMode:) keyEquivalent:@""];
    self.inSumItem.tag = SAFFIRE_IN_SUM_MONO;
    self.inSumItem.target = self;
    [self.menu addItem:self.inSumItem];

    [self.menu addItem:[NSMenuItem separatorItem]];

    /* Studio DSP */
    NSMenuItem *dspHeader = [[NSMenuItem alloc] initWithTitle:@"Procesamiento DSP en tiempo real" action:nil keyEquivalent:@""];
    dspHeader.enabled = NO;
    [self.menu addItem:dspHeader];

    self.hpfItem = [[NSMenuItem alloc] initWithTitle:@"  Filtro Pasa-Altos 80 Hz (Low-Cut)"
                                              action:@selector(onToggleHPF:) keyEquivalent:@""];
    self.hpfItem.target = self;
    [self.menu addItem:self.hpfItem];

    self.phase2Item = [[NSMenuItem alloc] initWithTitle:@"  Invertir Fase Canal 2 (Ø)"
                                                 action:@selector(onTogglePhase2:) keyEquivalent:@""];
    self.phase2Item.target = self;
    [self.menu addItem:self.phase2Item];

    self.limiterItem = [[NSMenuItem alloc] initWithTitle:@"  Limitador de Seguridad (Soft-Clip)"
                                                  action:@selector(onToggleLimiter:) keyEquivalent:@""];
    self.limiterItem.target = self;
    [self.menu addItem:self.limiterItem];

    NSMenuItem *gainMenuRoot = [[NSMenuItem alloc] initWithTitle:@"  Ganancia Digital de Entrada (Mic Boost)"
                                                          action:nil keyEquivalent:@""];
    NSMenu *gainSub = [[NSMenu alloc] init];
    NSMutableArray *gItems = [NSMutableArray array];
    NSArray *gains = @[@0, @6, @12, @18];
    for (NSNumber *g in gains) {
        NSString *t = [g intValue] == 0 ? @"0 dB (Unity)" : [NSString stringWithFormat:@"+%d dB", [g intValue]];
        NSMenuItem *gi = [[NSMenuItem alloc] initWithTitle:t action:@selector(onSelectInputGain:) keyEquivalent:@""];
        gi.tag = [g integerValue];
        gi.target = self;
        [gainSub addItem:gi];
        [gItems addObject:gi];
    }
    self.gainItems = gItems;
    gainMenuRoot.submenu = gainSub;
    [self.menu addItem:gainMenuRoot];

    [self.menu addItem:[NSMenuItem separatorItem]];

    /* Utilities */
    NSMenuItem *openMidi = [[NSMenuItem alloc] initWithTitle:@"Abrir Configuración de Audio MIDI"
                                                      action:@selector(onOpenAudioMIDISetup:) keyEquivalent:@""];
    openMidi.target = self;
    [self.menu addItem:openMidi];

    NSMenuItem *openSound = [[NSMenuItem alloc] initWithTitle:@"Abrir Ajustes de Sonido"
                                                       action:@selector(onOpenSoundSettings:) keyEquivalent:@""];
    openSound.target = self;
    [self.menu addItem:openSound];

    self.loginItem = [[NSMenuItem alloc] initWithTitle:@"Iniciar automáticamente al encender la Mac"
                                                action:@selector(onToggleLaunchAtLogin:) keyEquivalent:@""];
    self.loginItem.target = self;
    [self.menu addItem:self.loginItem];

    [self.menu addItem:[NSMenuItem separatorItem]];

    NSMenuItem *quitItem = [[NSMenuItem alloc] initWithTitle:@"Salir de Saffire 6 Control"
                                                      action:@selector(onQuit:) keyEquivalent:@"q"];
    quitItem.target = self;
    [self.menu addItem:quitItem];

    self.statusItem.menu = self.menu;

    /* Background status timer (1 Hz idle, boosted while menu is open) */
    [self refreshState];
    self.pollTimer = [NSTimer timerWithTimeInterval:0.25
                                             target:self
                                           selector:@selector(onPollTimer:)
                                           userInfo:nil
                                            repeats:YES];
    [[NSRunLoop currentRunLoop] addTimer:self.pollTimer forMode:NSRunLoopCommonModes];
}

- (void)applicationWillTerminate:(NSNotification *)notification {
    (void)notification;
    [self.pollTimer invalidate];
    if (self.midiBridge) {
        saffire_midi_stop(self.midiBridge);
        self.midiBridge = NULL;
    }
}

- (void)menuWillOpen:(NSMenu *)menu {
    (void)menu;
    self.menuOpen = YES;
    [self refreshState];
}

- (void)menuDidClose:(NSMenu *)menu {
    (void)menu;
    self.menuOpen = NO;
}

- (void)onPollTimer:(NSTimer *)timer {
    (void)timer;
    static int tick = 0;
    tick++;
    if (self.menuOpen || (tick % 8 == 0)) {
        [self refreshState];
    }
}

- (void)refreshState {
    AudioDeviceID dev = findSaffireDeviceID();
    SaffireMIDIStats mstats;
    saffire_midi_get_stats(self.midiBridge, &mstats);

    NSFont *monoSmall = [NSFont monospacedSystemFontOfSize:11.0 weight:NSFontWeightRegular];

    if (dev == kAudioObjectUnknown) {
        self.statusItem.button.title = @"S6 ○";
        self.statusHeaderItem.title = @"Focusrite Saffire 6 USB — Desconectada";
        self.meterInItem.attributedTitle = [[NSAttributedString alloc] initWithString:@"IN1  [········]   IN2 [········]"
                                                                           attributes:@{NSFontAttributeName: monoSmall}];
        self.meterOutItem.attributedTitle = [[NSAttributedString alloc] initWithString:@"OUT  [········] (sin audio)"
                                                                            attributes:@{NSFontAttributeName: monoSmall}];
        self.telemetryItem.attributedTitle = [[NSAttributedString alloc] initWithString:@"Conecta tu Saffire 6 USB (serie SU)"
                                                                             attributes:@{NSFontAttributeName: monoSmall}];
    } else {
        Float64 sr = 48000.0;
        UInt32 srSize = sizeof(sr);
        AudioObjectPropertyAddress srAddr = {
            kAudioDevicePropertyNominalSampleRate,
            kAudioObjectPropertyScopeGlobal,
            kAudioObjectPropertyElementMain
        };
        AudioObjectGetPropertyData(dev, &srAddr, 0, NULL, &srSize, &sr);

        SaffireTelemetry tel;
        memset(&tel, 0, sizeof(tel));
        UInt32 telSize = sizeof(tel);
        AudioObjectPropertyAddress telAddr = {
            kSaffireProp_Telemetry,
            kAudioObjectPropertyScopeGlobal,
            kAudioObjectPropertyElementMain
        };
        BOOL hasTel = (AudioObjectGetPropertyData(dev, &telAddr, 0, NULL, &telSize, &tel) == noErr);

        self.statusItem.button.title = (hasTel && tel.io_running) ? @"S6 ●" : @"S6 ◉";
        self.statusHeaderItem.title = [NSString stringWithFormat:@"Focusrite Saffire 6 USB — %.1f kHz (%@)",
                                       sr / 1000.0, (hasTel && tel.io_running) ? @"Activa" : @"En espera"];

        self.sr44Item.state = (sr < 46000.0) ? NSControlStateValueOn : NSControlStateValueOff;
        self.sr48Item.state = (sr >= 46000.0) ? NSControlStateValueOn : NSControlStateValueOff;

        UInt32 rt = 0, im = 0, hpf = 0, ph2 = 0, lim = 0;
        Float32 ig = 0.0f;
        getU32Prop(dev, kSaffireProp_RoutingMode, &rt);
        getU32Prop(dev, kSaffireProp_InputMode, &im);
        getU32Prop(dev, kSaffireProp_InputHPF, &hpf);
        getU32Prop(dev, kSaffireProp_InputPhaseInv2, &ph2);
        getU32Prop(dev, kSaffireProp_OutputLimiter, &lim);
        getF32Prop(dev, kSaffireProp_InputGainDB, &ig);

        self.rtMirrorItem.state   = (rt == SAFFIRE_OUT_MIRROR_12_34) ? NSControlStateValueOn : NSControlStateValueOff;
        self.rtDiscreteItem.state = (rt == SAFFIRE_OUT_DISCRETE_4CH) ? NSControlStateValueOn : NSControlStateValueOff;
        self.rtMonoItem.state     = (rt == SAFFIRE_OUT_MONO_CHECK)   ? NSControlStateValueOn : NSControlStateValueOff;

        self.inStereoItem.state = (im == SAFFIRE_IN_STEREO)   ? NSControlStateValueOn : NSControlStateValueOff;
        self.inMono1Item.state  = (im == SAFFIRE_IN_MONO_CH1) ? NSControlStateValueOn : NSControlStateValueOff;
        self.inMono2Item.state  = (im == SAFFIRE_IN_MONO_CH2) ? NSControlStateValueOn : NSControlStateValueOff;
        self.inSumItem.state    = (im == SAFFIRE_IN_SUM_MONO) ? NSControlStateValueOn : NSControlStateValueOff;

        self.hpfItem.state     = hpf ? NSControlStateValueOn : NSControlStateValueOff;
        self.phase2Item.state  = ph2 ? NSControlStateValueOn : NSControlStateValueOff;
        self.limiterItem.state = lim ? NSControlStateValueOn : NSControlStateValueOff;

        int igRounded = (int)lroundf(ig);
        for (NSMenuItem *gi in self.gainItems) {
            gi.state = ((int)gi.tag == igRounded) ? NSControlStateValueOn : NSControlStateValueOff;
        }

        if (hasTel) {
            NSString *inStr = [NSString stringWithFormat:@"IN1  %@  |  IN2 %@",
                               formatMeterBar(tel.in_peak[0]), formatMeterBar(tel.in_peak[1])];
            float outPeak = fmaxf(fmaxf(tel.out_peak[0], tel.out_peak[1]),
                                  fmaxf(tel.out_peak[2], tel.out_peak[3]));
            NSString *outStr = [NSString stringWithFormat:@"OUT  %@", formatMeterBar(outPeak)];
            double bufMs = (tel.sample_rate > 0) ? (1000.0 * (double)tel.out_rb_fill_frames / (double)tel.sample_rate) : 0.0;
            NSString *telStr = [NSString stringWithFormat:@"USB: Buf %.1f ms | Drift %+d ppm | Und %llu | Err %llu",
                                bufMs, tel.drift_adjust_ppm,
                                (unsigned long long)tel.out_underruns,
                                (unsigned long long)tel.usb_errors];

            self.meterInItem.attributedTitle  = [[NSAttributedString alloc] initWithString:inStr attributes:@{NSFontAttributeName: monoSmall}];
            self.meterOutItem.attributedTitle = [[NSAttributedString alloc] initWithString:outStr attributes:@{NSFontAttributeName: monoSmall}];
            self.telemetryItem.attributedTitle = [[NSAttributedString alloc] initWithString:telStr attributes:@{NSFontAttributeName: monoSmall}];
        }
    }

    NSString *midiStr = mstats.connected
        ? [NSString stringWithFormat:@"MIDI DIN: Activo (RX %llu / TX %llu msgs)",
           (unsigned long long)mstats.rx_messages, (unsigned long long)mstats.tx_messages]
        : @"MIDI DIN: Esperando interfaz...";
    self.midiStatusItem.attributedTitle = [[NSAttributedString alloc] initWithString:midiStr
                                                                          attributes:@{NSFontAttributeName: monoSmall}];
    self.loginItem.state = [self isLaunchAtLoginEnabled] ? NSControlStateValueOn : NSControlStateValueOff;
}

/* ---------------- Actions ---------------- */

- (void)onSetDefaultDevice:(id)sender {
    (void)sender;
    AudioDeviceID dev = findSaffireDeviceID();
    if (dev == kAudioObjectUnknown) return;

    AudioObjectPropertyAddress outAddr = {
        kAudioHardwarePropertyDefaultOutputDevice,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    AudioObjectPropertyAddress sysAddr = {
        kAudioHardwarePropertyDefaultSystemOutputDevice,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    AudioObjectPropertyAddress inAddr = {
        kAudioHardwarePropertyDefaultInputDevice,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    AudioObjectSetPropertyData(kAudioObjectSystemObject, &outAddr, 0, NULL, sizeof(dev), &dev);
    AudioObjectSetPropertyData(kAudioObjectSystemObject, &sysAddr, 0, NULL, sizeof(dev), &dev);
    AudioObjectSetPropertyData(kAudioObjectSystemObject, &inAddr,  0, NULL, sizeof(dev), &dev);
}

- (void)onSelectSampleRate:(NSMenuItem *)sender {
    AudioDeviceID dev = findSaffireDeviceID();
    if (dev == kAudioObjectUnknown) return;
    Float64 sr = (Float64)sender.tag;
    AudioObjectPropertyAddress addr = {
        kAudioDevicePropertyNominalSampleRate,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    AudioObjectSetPropertyData(dev, &addr, 0, NULL, sizeof(sr), &sr);
    [self refreshState];
}

- (void)onSelectRouting:(NSMenuItem *)sender {
    setU32Prop(findSaffireDeviceID(), kSaffireProp_RoutingMode, (UInt32)sender.tag);
    [self refreshState];
}

- (void)onSelectInputMode:(NSMenuItem *)sender {
    setU32Prop(findSaffireDeviceID(), kSaffireProp_InputMode, (UInt32)sender.tag);
    [self refreshState];
}

- (void)onToggleHPF:(id)sender {
    (void)sender;
    AudioDeviceID dev = findSaffireDeviceID();
    UInt32 cur = 0;
    if (getU32Prop(dev, kSaffireProp_InputHPF, &cur)) {
        setU32Prop(dev, kSaffireProp_InputHPF, cur ? 0 : 1);
    }
    [self refreshState];
}

- (void)onTogglePhase2:(id)sender {
    (void)sender;
    AudioDeviceID dev = findSaffireDeviceID();
    UInt32 cur = 0;
    if (getU32Prop(dev, kSaffireProp_InputPhaseInv2, &cur)) {
        setU32Prop(dev, kSaffireProp_InputPhaseInv2, cur ? 0 : 1);
    }
    [self refreshState];
}

- (void)onToggleLimiter:(id)sender {
    (void)sender;
    AudioDeviceID dev = findSaffireDeviceID();
    UInt32 cur = 0;
    if (getU32Prop(dev, kSaffireProp_OutputLimiter, &cur)) {
        setU32Prop(dev, kSaffireProp_OutputLimiter, cur ? 0 : 1);
    }
    [self refreshState];
}

- (void)onSelectInputGain:(NSMenuItem *)sender {
    setF32Prop(findSaffireDeviceID(), kSaffireProp_InputGainDB, (Float32)sender.tag);
    [self refreshState];
}

- (void)onOpenAudioMIDISetup:(id)sender {
    (void)sender;
    [[NSWorkspace sharedWorkspace] openApplicationAtURL:[NSURL fileURLWithPath:@"/System/Applications/Utilities/Audio MIDI Setup.app"]
                                          configuration:[NSWorkspaceOpenConfiguration configuration]
                                      completionHandler:nil];
}

- (void)onOpenSoundSettings:(id)sender {
    (void)sender;
    [[NSWorkspace sharedWorkspace] openURL:[NSURL URLWithString:@"x-apple.systempreferences:com.apple.Sound-Settings.extension"]];
}

- (void)onToggleLaunchAtLogin:(id)sender {
    (void)sender;
    NSString *path = [self launchAgentPath];
    NSFileManager *fm = [NSFileManager defaultManager];
    if ([fm fileExistsAtPath:path]) {
        [fm removeItemAtPath:path error:nil];
    } else {
        NSString *dir = [path stringByDeletingLastPathComponent];
        [fm createDirectoryAtPath:dir withIntermediateDirectories:YES attributes:nil error:nil];
        NSString *exePath = [[NSBundle mainBundle] executablePath];
        NSDictionary *plist = @{
            @"Label": @LAUNCH_AGENT_LABEL,
            @"ProgramArguments": @[exePath],
            @"RunAtLoad": @YES,
            @"KeepAlive": @NO
        };
        [plist writeToFile:path atomically:YES];
    }
    [self refreshState];
}

- (void)onQuit:(id)sender {
    (void)sender;
    [NSApp terminate:nil];
}

@end

int main(int argc, const char *argv[]) {
    (void)argc; (void)argv;
    @autoreleasepool {
        NSApplication *app = [NSApplication sharedApplication];
        [app setActivationPolicy:NSApplicationActivationPolicyAccessory];
        SaffireAppDelegate *delegate = [[SaffireAppDelegate alloc] init];
        app.delegate = delegate;
        [app run];
    }
    return 0;
}
