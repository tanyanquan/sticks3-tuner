/* Monophonic fundamental-frequency detection via FFT-accelerated autocorrelation. */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "esp_err.h"

/* Analysis window length in samples. Must be a power of two (FFT). At 16 kHz a
 * 4096-point window (256 ms) resolves fundamentals down to ~27 Hz with strong
 * SNR averaging for weak/low notes. */
#define PITCH_WINDOW   4096

typedef struct {
    bool   voiced;       /* true when a stable pitch was found above the gates */
    float  freq_hz;      /* detected fundamental, valid when voiced */
    float  confidence;   /* 0..1 autocorrelation clarity */
} pitch_result_t;

/* Initialize the esp-dsp FFT tables. Call once before pitch_detect(). */
esp_err_t pitch_init(void);

/* Run detection over `n` int16 samples (n must be >= PITCH_WINDOW; the first
 * PITCH_WINDOW are used). */
pitch_result_t pitch_detect(const int16_t *samples, size_t n);
