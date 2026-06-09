/*
 * Microphone capture for the M5Stack StickS3.
 *
 * The StickS3 mic is wired through an ES8311 codec (I2C control) that streams
 * audio over I2S-std. This mirrors the IDF example
 *   examples/peripherals/i2s/i2s_codec/i2s_es8311
 * but configures the codec for the ADC (input) path only.
 */
#include <string.h>
#include <math.h>
#include "audio.h"
#include "board.h"
#include "driver/i2s_std.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "esp_check.h"
#include "esp_log.h"
#include "power.h"

#define MCLK_MULTIPLE        I2S_MCLK_MULTIPLE_256
#define MIC_GAIN_DB          (42.0f)
/* The ES8311 is a mono ADC; we run I2S in mono/left-slot mode and read mono
 * samples directly. (Stereo gives all-zero reads on this codec.) */
#define SCRATCH_FRAMES       512

/* Reference-tone synthesis. The amp is left enabled (audio_init) so a press only
 * fades the audio in/out — toggling the amp per press was the source of the pop. */
#define TWO_PI       6.28318530718f
#define TONE_VOL     85       /* codec output volume 0..100 */
#define TONE_AMP     12000    /* int16 sine amplitude */
#define TONE_CHUNK   256      /* samples per feed (~16 ms) */
#define TONE_FADE    640      /* fade in/out samples (~40 ms) */

static const char *TAG = "audio";

static i2s_chan_handle_t        s_rx = NULL;
static i2s_chan_handle_t        s_tx = NULL;
static esp_codec_dev_handle_t   s_codec = NULL;
static int16_t                  s_scratch[SCRATCH_FRAMES];
static float                    s_level;

static esp_err_t i2s_init(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(BOARD_I2S_PORT, I2S_ROLE_MASTER);
    chan_cfg.auto_clear = true;
    /* Full duplex (tx+rx) like the proven IDF es8311 example — keeps the codec
     * data interface out of the half-paired "duplex" state and ensures the ADC
     * clock tree is fully brought up. We only read from rx. */
    ESP_RETURN_ON_ERROR(i2s_new_channel(&chan_cfg, &s_tx, &s_rx), TAG, "i2s_new_channel failed");

    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = BOARD_I2S_MCLK_GPIO,
            .bclk = BOARD_I2S_BCLK_GPIO,
            .ws   = BOARD_I2S_WS_GPIO,
            .dout = BOARD_I2S_DOUT_GPIO,
            .din  = BOARD_I2S_DIN_GPIO,
            .invert_flags = { false, false, false },
        },
    };
    std_cfg.clk_cfg.mclk_multiple = MCLK_MULTIPLE;

    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_tx, &std_cfg), TAG, "i2s init tx failed");
    ESP_RETURN_ON_ERROR(i2s_channel_init_std_mode(s_rx, &std_cfg), TAG, "i2s init rx failed");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(s_tx), TAG, "i2s enable tx failed");
    ESP_RETURN_ON_ERROR(i2s_channel_enable(s_rx), TAG, "i2s enable rx failed");
    return ESP_OK;
}

static esp_err_t codec_init(i2c_master_bus_handle_t i2c_bus)
{
    audio_codec_i2c_cfg_t i2c_cfg = {
        .port = BOARD_I2C_PORT,
        /* esp_codec_dev expects the 8-bit address; it does addr>>1 internally.
         * ES8311_CODEC_DEFAULT_ADDR (0x30) >> 1 == 0x18, our 7-bit address. */
        .addr = ES8311_CODEC_DEFAULT_ADDR,
        .bus_handle = i2c_bus,
    };
    const audio_codec_ctrl_if_t *ctrl_if = audio_codec_new_i2c_ctrl(&i2c_cfg);
    ESP_RETURN_ON_FALSE(ctrl_if, ESP_FAIL, TAG, "new i2c ctrl failed");

    audio_codec_i2s_cfg_t i2s_cfg = {
        .port = BOARD_I2S_PORT,
        .rx_handle = s_rx,
        .tx_handle = s_tx,
    };
    const audio_codec_data_if_t *data_if = audio_codec_new_i2s_data(&i2s_cfg);
    ESP_RETURN_ON_FALSE(data_if, ESP_FAIL, TAG, "new i2s data failed");

    const audio_codec_gpio_if_t *gpio_if = audio_codec_new_gpio();
    es8311_codec_cfg_t es_cfg = {
        .ctrl_if    = ctrl_if,
        .gpio_if    = gpio_if,
        .codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH, /* full clock/power tree (mic+spk) */
        .master_mode = false,                       /* ESP is I2S master, codec is slave */
        .use_mclk    = true,
        .pa_pin      = -1,                          /* speaker PA unused */
        .mclk_div    = 256,
    };
    const audio_codec_if_t *es_if = es8311_codec_new(&es_cfg);
    ESP_RETURN_ON_FALSE(es_if, ESP_FAIL, TAG, "es8311_codec_new failed");

    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_IN_OUT,
        .codec_if = es_if,
        .data_if  = data_if,
    };
    s_codec = esp_codec_dev_new(&dev_cfg);
    ESP_RETURN_ON_FALSE(s_codec, ESP_FAIL, TAG, "esp_codec_dev_new failed");

    esp_codec_dev_sample_info_t sample_cfg = {
        .bits_per_sample = 16,
        .channel         = 1,
        .channel_mask    = I2S_STD_SLOT_LEFT,
        .sample_rate     = AUDIO_SAMPLE_RATE,
    };
    ESP_RETURN_ON_FALSE(esp_codec_dev_open(s_codec, &sample_cfg) == ESP_CODEC_DEV_OK,
                        ESP_FAIL, TAG, "codec open failed");
    ESP_RETURN_ON_FALSE(esp_codec_dev_set_in_gain(s_codec, MIC_GAIN_DB) == ESP_CODEC_DEV_OK,
                        ESP_FAIL, TAG, "set in gain failed");
    return ESP_OK;
}

esp_err_t audio_init(i2c_master_bus_handle_t i2c_bus)
{
    ESP_RETURN_ON_ERROR(i2s_init(), TAG, "i2s init");
    ESP_RETURN_ON_ERROR(codec_init(i2c_bus), TAG, "codec init");
    /* Set the output volume once. The speaker amp is enabled on demand by the
     * button task (and lazily disabled after use) to save power. */
    esp_codec_dev_set_out_vol(s_codec, TONE_VOL);
    ESP_LOGI(TAG, "audio ready: %d Hz, ES8311, gain %.0f dB", AUDIO_SAMPLE_RATE, MIC_GAIN_DB);
    return ESP_OK;
}

static float buffer_rms(const int16_t *x, size_t n)
{
    float mean = 0.0f;
    for (size_t i = 0; i < n; i++) {
        mean += x[i];
    }
    mean /= (float)n;
    float ss = 0.0f;
    for (size_t i = 0; i < n; i++) {
        float v = (float)x[i] - mean;
        ss += v * v;
    }
    return sqrtf(ss / (float)n);
}

int audio_read(int16_t *dst, size_t samples)
{
    if (samples > AUDIO_MAX_FRAMES) {
        samples = AUDIO_MAX_FRAMES;
    }
    size_t got = 0;
    while (got < samples) {
        size_t want = samples - got;
        if (want > SCRATCH_FRAMES) {
            want = SCRATCH_FRAMES;
        }
        /* Mono: esp_codec_dev_read length is in bytes = one int16 per sample. */
        int bytes = (int)(want * sizeof(int16_t));
        if (esp_codec_dev_read(s_codec, s_scratch, bytes) != ESP_CODEC_DEV_OK) {
            return (int)got > 0 ? (int)got : -1;
        }
        memcpy(dst + got, s_scratch, want * sizeof(int16_t));
        got += want;
    }
    s_level = buffer_rms(dst, samples);
    return (int)samples;
}

float audio_level(void) { return s_level; }

static float s_tone_phase;
static float s_tone_dph;
static int   s_tone_n;        /* samples since start (for fade-in) */
static bool  s_tone_on;

esp_err_t audio_tone_start(float hz)
{
    if (!s_codec || !s_tx || hz <= 0.0f) {
        return ESP_ERR_INVALID_STATE;
    }
    s_tone_phase = 0.0f;
    s_tone_dph   = TWO_PI * hz / (float)AUDIO_SAMPLE_RATE;
    s_tone_n     = 0;
    s_tone_on    = true;
    return ESP_OK;
}

void audio_tone_set_freq(float hz)
{
    if (hz > 0.0f) {
        s_tone_dph = TWO_PI * hz / (float)AUDIO_SAMPLE_RATE;   /* phase stays continuous */
    }
}

void audio_tone_feed(void)
{
    if (!s_tone_on) {
        return;
    }
    static int16_t tbuf[TONE_CHUNK];
    for (int i = 0; i < TONE_CHUNK; i++) {
        float env = (s_tone_n < TONE_FADE) ? (float)s_tone_n / TONE_FADE : 1.0f;
        tbuf[i] = (int16_t)(env * TONE_AMP * sinf(s_tone_phase));
        s_tone_phase += s_tone_dph;
        if (s_tone_phase > TWO_PI) s_tone_phase -= TWO_PI;
        s_tone_n++;
    }
    size_t bw = 0;
    i2s_channel_write(s_tx, tbuf, sizeof(tbuf), &bw, 1000);
}

void audio_tone_stop(void)
{
    if (!s_tone_on) {
        return;
    }
    /* Fade out over ~40 ms so the speaker returns to silence cleanly; the amp
     * stays enabled, so there is no on/off pop. */
    static int16_t tbuf[TONE_CHUNK];
    for (int done = 0; done < TONE_FADE; ) {
        int c = (TONE_FADE - done < TONE_CHUNK) ? (TONE_FADE - done) : TONE_CHUNK;
        for (int i = 0; i < c; i++) {
            float env = (float)(TONE_FADE - (done + i)) / TONE_FADE;
            tbuf[i] = (int16_t)(env * TONE_AMP * sinf(s_tone_phase));
            s_tone_phase += s_tone_dph;
            if (s_tone_phase > TWO_PI) s_tone_phase -= TWO_PI;
        }
        size_t bw = 0;
        i2s_channel_write(s_tx, tbuf, c * sizeof(int16_t), &bw, 1000);
        done += c;
    }
    s_tone_on = false;
}
