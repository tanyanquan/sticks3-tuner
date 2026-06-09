/* Small shared state from the tuner analysis loop. */
#pragma once

/* MIDI number of the currently detected note, or -1 when no pitch. */
int tuner_detected_midi(void);
