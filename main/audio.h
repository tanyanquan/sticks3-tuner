/* Microphone capture via the ES8311 codec (I2S-std RX). */
#pragma once

#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

#define AUDIO_SAMPLE_RATE   16000   /* Hz */
#define AUDIO_MAX_FRAMES    4096    /* max samples per audio_read() call */

/* Initialize the I2S-std channel and the ES8311 codec (ADC/mic path only).
 * The I2C bus is shared with other on-board devices, so it is created by the
 * caller and passed in. */
esp_err_t audio_init(i2c_master_bus_handle_t i2c_bus);

/* Read up to `samples` mono int16 samples from the mic (ES8311 mono ADC, left
 * slot). Returns the number of samples read, or a negative value on error. */
int audio_read(int16_t *dst, size_t samples);

/* DC-removed RMS (int16 scale) of the most recent audio_read() — mic level. */
float audio_level(void);

/* Reference-tone playback out the speaker, driven while a button is held:
 *   audio_tone_start(hz)  - enable amp, begin a tone
 *   audio_tone_feed()     - emit one ~16 ms chunk (call repeatedly while held)
 *   audio_tone_stop()     - fade out and mute the amp
 */
esp_err_t audio_tone_start(float hz);
void      audio_tone_set_freq(float hz);   /* retune mid-tone (continuous phase) */
void      audio_tone_feed(void);
void      audio_tone_stop(void);
