/*
 * Fundamental-frequency estimator using FFT-accelerated autocorrelation.
 *
 * Autocorrelation is computed via the Wiener-Khinchin theorem:
 *     r = IFFT(|FFT(x)|^2)
 * using esp-dsp's SIMD-optimized radix-2 FFT (dsps_fft2r_fc32) on the ESP32-S3
 * vector unit. This is O(N log N) instead of YIN's O(N^2), which is what lets
 * us afford a long 4096-sample window for better sensitivity.
 *
 * The window is zero-padded to twice its length before the transform so that
 * IFFT(|FFT(x)|^2) yields the LINEAR autocorrelation. Without the padding the
 * FFT's implicit periodicity wraps the window's tail into its head, giving a
 * *circular* autocorrelation whose peak is distorted (a small cents bias) and
 * which can spawn spurious/octave peaks.
 *
 * Pitch = first strong peak of the normalized autocorrelation r[tau]/r[0]
 * (a McLeod-style clarity measure). Picking the lowest-lag strong peak avoids
 * sub-octave errors; the peak height gives a natural 0..1 confidence.
 */
#include <math.h>
#include <string.h>
#include "pitch.h"
#include "audio.h"
#include "esp_dsp.h"
#include "esp_log.h"

#define PITCH_MIN_HZ    27.5f   /* piano A0 */
#define PITCH_MAX_HZ    2000.0f
#define RMS_GATE        50.0f   /* silence gate on int16 RMS (~-56 dBFS) */
#define CLARITY_GATE    0.60f   /* min normalized-autocorrelation peak height */
#define PEAK_FRACTION   0.80f   /* accept the first peak >= this * global max */

#define WIN_N           PITCH_WINDOW         /* mic samples per analysis window */
/* Zero-pad the window to 2x its length so IFFT(|FFT|^2) is the linear (not
 * circular) autocorrelation. Must be a power of two and <= CONFIG_DSP_MAX_FFT_SIZE. */
#define FFT_N           (2 * PITCH_WINDOW)   /* zero-padded complex FFT size */

static const char *TAG = "pitch";

/* Complex FFT working buffer (interleaved re,im). 16-byte aligned for SIMD. */
static __attribute__((aligned(16))) float s_cf[2 * FFT_N];
static bool s_ready;

esp_err_t pitch_init(void)
{
    esp_err_t err = dsps_fft2r_init_fc32(NULL, FFT_N);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "FFT init failed: %d (raise CONFIG_DSP_MAX_FFT_SIZE?)", err);
        return err;
    }
    s_ready = true;
    return ESP_OK;
}

pitch_result_t pitch_detect(const int16_t *samples, size_t n)
{
    pitch_result_t out = { .voiced = false, .freq_hz = 0.0f, .confidence = 0.0f };
    if (!s_ready || n < (size_t)WIN_N) {
        return out;
    }

    /* DC mean (in int16 units) over the analysis window. */
    float mean = 0.0f;
    for (int i = 0; i < WIN_N; i++) {
        mean += samples[i];
    }
    mean /= (float)WIN_N;

    /* Load the DC-removed window into the low half (scaled to ~[-1,1] for float
     * precision) and accumulate energy for the silence gate. */
    double energy = 0.0;
    for (int i = 0; i < WIN_N; i++) {
        float v = (float)samples[i] - mean;
        energy += (double)v * v;
        s_cf[2 * i]     = v * (1.0f / 32768.0f);
        s_cf[2 * i + 1] = 0.0f;
    }
    /* Zero-pad the upper half -> linear (not circular) autocorrelation. */
    memset(&s_cf[2 * WIN_N], 0, sizeof(float) * 2 * (FFT_N - WIN_N));

    float rms = sqrtf((float)(energy / WIN_N));
    if (rms < RMS_GATE) {
        return out;   /* too quiet */
    }

    /* Forward FFT, then power spectrum |X|^2 (real), then FFT again — for a real
     * even-symmetric spectrum that yields the autocorrelation in the real part. */
    dsps_fft2r_fc32(s_cf, FFT_N);
    dsps_bit_rev_fc32(s_cf, FFT_N);
    for (int k = 0; k < FFT_N; k++) {
        float re = s_cf[2 * k];
        float im = s_cf[2 * k + 1];
        s_cf[2 * k]     = re * re + im * im;
        s_cf[2 * k + 1] = 0.0f;
    }
    dsps_fft2r_fc32(s_cf, FFT_N);
    dsps_bit_rev_fc32(s_cf, FFT_N);
    /* r[tau] (linear autocorrelation) is now s_cf[2*tau]; r[0] = s_cf[0]. */

    float r0 = s_cf[0];
    if (r0 <= 0.0f) {
        return out;
    }

    int min_tau = (int)(AUDIO_SAMPLE_RATE / PITCH_MAX_HZ);   /* ~8 */
    int max_tau = (int)(AUDIO_SAMPLE_RATE / PITCH_MIN_HZ);   /* ~582 */
    if (max_tau > WIN_N - 1) {
        max_tau = WIN_N - 1;   /* valid linear-lag range is [0, WIN_N) */
    }

    /* Skip the zero-lag main lobe: a real tone makes the autocorrelation dip
     * negative before its fundamental peak, but low-pass mic hiss stays positive
     * near tau=0. Without this we'd lock onto the smallest lag (a bogus ~2000 Hz)
     * whenever it's quiet. No negative crossing at all => not a tone. */
    int start = -1;
    for (int t = 1; t <= max_tau; t++) {
        if (s_cf[2 * t] < 0.0f) {
            start = t;
            break;
        }
    }
    if (start < 0) {
        return out;
    }
    if (start < min_tau) {
        start = min_tau;
    }

    /* Highest peak past the main lobe, then the FIRST peak reaching
     * PEAK_FRACTION of it (lowest lag -> fundamental, not an octave down). */
    float hmax = 0.0f;
    for (int t = start; t <= max_tau; t++) {
        if (s_cf[2 * t] > hmax) {
            hmax = s_cf[2 * t];
        }
    }
    if (hmax <= 0.0f) {
        return out;
    }
    float thresh = PEAK_FRACTION * hmax;

    int best = -1;
    for (int t = start; t < max_tau; t++) {
        float v = s_cf[2 * t];
        if (v >= thresh && v >= s_cf[2 * (t - 1)] && v >= s_cf[2 * (t + 1)]) {
            best = t;
            break;
        }
    }
    if (best <= 0) {
        return out;   /* no clear periodic peak */
    }

    float clarity = s_cf[2 * best] / r0;
    if (clarity < CLARITY_GATE) {
        return out;   /* not periodic enough */
    }

    /* Parabolic interpolation around the peak for sub-sample lag. */
    float tau = (float)best;
    if (best < max_tau) {
        float a = s_cf[2 * (best - 1)];
        float b = s_cf[2 * best];
        float c = s_cf[2 * (best + 1)];
        float denom = a - 2.0f * b + c;
        if (fabsf(denom) > 1e-12f) {
            tau = best + 0.5f * (a - c) / denom;
        }
    }

    out.voiced     = true;
    out.freq_hz    = (float)AUDIO_SAMPLE_RATE / tau;
    out.confidence = clarity > 1.0f ? 1.0f : clarity;
    return out;
}
