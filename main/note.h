/* Convert a frequency to the nearest musical note + cents offset. */
#pragma once

#include <stdbool.h>

typedef struct {
    const char *name;   /* "C", "C#", "D", "Eb", ... "B" */
    int         octave; /* scientific pitch notation, e.g. A4 = reference Hz */
    int         midi;   /* MIDI note number (A4 = 69) */
    float       cents;  /* offset from the nearest note, -50..+50 */
    bool        valid;
} note_t;

/* A4 tuning reference. 442 Hz is the Chinese-orchestra default (440 elsewhere,
 * 443 some European orchestras, 415 baroque). Adjustable at runtime. */
#define NOTE_A4_DEFAULT_HZ  442.0f
#define NOTE_A4_MIN_HZ      430.0f
#define NOTE_A4_MAX_HZ      450.0f

void  note_set_a4(float hz);   /* clamped to [MIN,MAX] */
float note_get_a4(void);

note_t note_from_freq(float freq_hz);

/* MIDI helpers (relative to the current A4 reference; A4 = MIDI 69). */
float  note_midi_to_freq(int midi);
note_t note_from_midi(int midi);
