/* LVGL-based tuner display on the StickS3 ST7789 LCD. */
#pragma once

#include <stdbool.h>
#include "esp_err.h"

typedef struct {
    bool  voiced;       /* a note is currently detected */
    char  note[4];      /* e.g. "Bb" */
    int   octave;       /* scientific pitch, e.g. 4 */
    float cents;        /* -50..+50 */
    float freq_hz;      /* detected frequency */
    int   ref_hz;       /* current A4 reference, e.g. 442 */
    int   batt_pct;     /* battery 0..100, or -1 if unknown */
} tuner_display_t;

/* Bring up the LCD + LVGL and start the rendering task. */
esp_err_t ui_init(void);

/* Thread-safe: hand the latest reading to the UI (called from the audio task). */
void ui_set(const tuner_display_t *d);

/* Mark user activity (sound, button, motion) to keep the backlight bright. */
void ui_ping_activity(void);

/* Pop the music-note emoji on screen for ~2 s (IR easter egg). */
void ui_show_emoji(void);

/* Show/hide the small "IR" indicator while in the prank transmit mode. */
void ui_set_ir_mode(bool on);
