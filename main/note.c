#include <math.h>
#include "note.h"

/* Mixed sharp/flat spelling that matches common band/orchestra usage:
 * sharps for C#/F#/G#, flats for Eb/Bb. */
static const char *NAMES[12] = {
    "C", "C#", "D", "Eb", "E", "F", "F#", "G", "G#", "A", "Bb", "B"
};

static volatile float s_a4 = NOTE_A4_DEFAULT_HZ;

void note_set_a4(float hz)
{
    if (hz < NOTE_A4_MIN_HZ) hz = NOTE_A4_MIN_HZ;
    if (hz > NOTE_A4_MAX_HZ) hz = NOTE_A4_MAX_HZ;
    s_a4 = hz;
}

float note_get_a4(void)
{
    return s_a4;
}

float note_midi_to_freq(int midi)
{
    return s_a4 * powf(2.0f, (float)(midi - 69) / 12.0f);
}

note_t note_from_midi(int midi)
{
    note_t out = { .name = "-", .octave = 0, .midi = -1, .cents = 0.0f, .valid = false };
    if (midi < 0 || midi > 127) {
        return out;
    }
    out.name   = NAMES[midi % 12];
    out.octave = midi / 12 - 1;
    out.midi   = midi;
    out.valid  = true;
    return out;
}

note_t note_from_freq(float freq_hz)
{
    note_t out = { .name = "-", .octave = 0, .midi = -1, .cents = 0.0f, .valid = false };
    if (freq_hz <= 0.0f) {
        return out;
    }

    /* MIDI note number relative to the A4 reference (A4 = 69). */
    float midi = 69.0f + 12.0f * log2f(freq_hz / s_a4);
    int nearest = (int)lroundf(midi);
    if (nearest < 0 || nearest > 127) {
        return out;
    }

    float cents = (midi - nearest) * 100.0f;
    if (cents > 50.0f)  cents = 50.0f;
    if (cents < -50.0f) cents = -50.0f;

    out.name   = NAMES[nearest % 12];
    out.octave = nearest / 12 - 1;   /* MIDI 60 = C4 */
    out.midi   = nearest;
    out.cents  = cents;
    out.valid  = true;
    return out;
}
