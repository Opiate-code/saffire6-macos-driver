#ifndef SAFFIRE_MIDI_H
#define SAFFIRE_MIDI_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct SaffireMIDIBridge SaffireMIDIBridge;

typedef struct {
    bool     connected;
    uint64_t rx_bytes;
    uint64_t tx_bytes;
    uint64_t rx_messages;
    uint64_t tx_messages;
} SaffireMIDIStats;

/* Start the CoreMIDI <-> USB Interface 1 (EP 0x03 OUT / EP 0x84 IN) bridge with hot-plug support */
SaffireMIDIBridge *saffire_midi_start(void);

/* Stop and release CoreMIDI ports and USB Interface 1 */
void saffire_midi_stop(SaffireMIDIBridge *bridge);

/* Query live MIDI connection & traffic statistics */
void saffire_midi_get_stats(SaffireMIDIBridge *bridge, SaffireMIDIStats *stats);

#ifdef __cplusplus
}
#endif

#endif /* SAFFIRE_MIDI_H */
