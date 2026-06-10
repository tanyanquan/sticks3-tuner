/*
 * Portable chromatic tuner for the M5Stack StickS3 (ESP32-S3).
 *
 *   mic (ES8311 / I2S) --> FFT autocorrelation pitch --> nearest note + cents --> LCD (LVGL)
 *
 * app_main brings up power, the shared I2C bus, audio and the UI, then runs the
 * analysis loop in a dedicated task. The task keeps a sliding window and advances
 * by HOP samples each iteration, so the long (256 ms) window still updates often.
 */
#include <string.h>
#include "audio.h"
#include "pitch.h"
#include "note.h"
#include "ui.h"
#include "power.h"
#include "buttons.h"
#include "imu.h"
#include "ir.h"
#include "tuner.h"
#include "board.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "tuner";

#define HOP_SAMPLES   1024                       /* slide step (~64 ms @ 16 kHz) */
#define HOLD_FRAMES   6                          /* keep last note ~0.4 s through decay */

/* "Activity" for the backlight/auto-power-off timer means the user is actually
 * playing into the close mic — a *sustained, loud* note — not a stray ambient
 * sound that merely cleared the detection gate. Without this, room noise in a
 * band/orchestra setting keeps pinging activity and the device never dims or
 * powers off. ACTIVITY_LEVEL is a mic-RMS floor and is environment-dependent:
 * it's defaulted low (safe — never powers off mid-note), watch the "lvl" in the
 * per-note log and raise it to sit between your instrument and the room. */
#define ACTIVITY_FRAMES  15                      /* ~1 s of sustained note before it counts */
#define ACTIVITY_LEVEL   200.0f                  /* min mic RMS for "playing" vs ambient (TUNE) */

/* Sliding analysis buffer (file-static to keep it off the task stack). */
static int16_t s_window[PITCH_WINDOW];

/* Current detected note (MIDI), shared with the button task for the easter egg. */
static volatile int s_detected_midi = -1;

int tuner_detected_midi(void)
{
    return s_detected_midi;
}

static i2c_master_bus_handle_t i2c_bus_init(void)
{
    i2c_master_bus_config_t cfg = {
        .i2c_port = BOARD_I2C_PORT,
        .sda_io_num = BOARD_I2C_SDA_GPIO,
        .scl_io_num = BOARD_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus = NULL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &bus));
    return bus;
}

static void tuner_task(void *arg)
{
    float ema = 0.0f;             /* smoothed frequency */
    bool  have_ema = false;
    tuner_display_t last = { 0 }; /* last detected note, for note-hold */
    int   hold = 0;
    int   act_run = 0;            /* consecutive loud, voiced frames (real playing) */
    int   batt_pct = -1;          /* cached battery level */
    unsigned batt_count = 0;

    /* Prime the window with a full frame. */
    if (audio_read(s_window, PITCH_WINDOW) < PITCH_WINDOW) {
        ESP_LOGE(TAG, "initial audio read failed");
    }

    while (1) {
        /* Slide the window left by HOP and read HOP fresh samples into the tail. */
        memmove(s_window, s_window + HOP_SAMPLES, (PITCH_WINDOW - HOP_SAMPLES) * sizeof(int16_t));
        int got = audio_read(s_window + (PITCH_WINDOW - HOP_SAMPLES), HOP_SAMPLES);
        if (got < HOP_SAMPLES) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        pitch_result_t p = pitch_detect(s_window, PITCH_WINDOW);
        tuner_display_t d = { 0 };

        if (p.voiced) {
            if (!have_ema) {
                ema = p.freq_hz;
                have_ema = true;
            } else {
                /* Reset the average on an octave/large jump so a new note locks
                 * on quickly instead of gliding. */
                float ratio = p.freq_hz / ema;
                if (ratio < 0.94f || ratio > 1.06f) {
                    ema = p.freq_hz;
                } else {
                    ema = 0.7f * ema + 0.3f * p.freq_hz;
                }
            }
            note_t nt = note_from_freq(ema);
            if (nt.valid) {
                d.voiced = true;
                strncpy(d.note, nt.name, sizeof(d.note) - 1);
                d.octave = nt.octave;
                d.cents = nt.cents;
                d.freq_hz = ema;
                s_detected_midi = nt.midi;
                last = d;
                hold = HOLD_FRAMES;

                /* Count consecutive loud, voiced frames so only sustained close-mic
                 * playing — not a transient room noise — registers as activity. */
                if (audio_level() >= ACTIVITY_LEVEL) {
                    if (act_run < ACTIVITY_FRAMES) act_run++;
                } else {
                    act_run = 0;
                }

                ESP_LOGI(TAG, "%s%d  %+.0f cents  (%.1f Hz, conf %.2f, lvl %.0f)",
                         d.note, d.octave, d.cents, d.freq_hz, p.confidence, audio_level());
            }
        } else if (hold > 0) {
            /* Keep showing the last note while a plucked string decays. */
            hold--;
            d = last;
        } else {
            have_ema = false;
            s_detected_midi = -1;
            act_run = 0;
        }

        /* Only sustained playing (not a stray ambient blip) keeps the device
         * awake; the display itself still updates on any detected pitch. */
        if (act_run >= ACTIVITY_FRAMES) {
            ui_ping_activity();
        }

        d.ref_hz = (int)(note_get_a4() + 0.5f);

        /* Refresh battery every ~3 s (I2C read); cache between updates. */
        if (batt_count++ % 48 == 0) {
            int b = power_battery_percent();
            if (b >= 0) batt_pct = b;
        }
        d.batt_pct = batt_pct;

        ui_set(&d);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "StickS3 tuner starting");

    /* Shared I2C bus first, then power on the L3B rail (codec + LCD backlight)
     * via the PMIC before touching the codec. */
    i2c_master_bus_handle_t bus = i2c_bus_init();
    ESP_ERROR_CHECK(power_init(bus));
    power_i2c_scan(bus);   /* diagnostic: should list 0x18 (codec), 0x68 (IMU), 0x6e (PMIC) */

    ESP_ERROR_CHECK(audio_init(bus));
    ESP_ERROR_CHECK(pitch_init());   /* esp-dsp FFT tables */
    ESP_ERROR_CHECK(ui_init());
    buttons_start();                 /* KEY1 play tone, KEY2 reference toggle */
    if (imu_start(bus) != ESP_OK) {  /* tilt -> playback-note select (non-fatal) */
        ESP_LOGW(TAG, "IMU init failed; tilt control disabled");
    }
    if (ir_init() != ESP_OK) {       /* IR easter egg (non-fatal) */
        ESP_LOGW(TAG, "IR init failed; prank mode disabled");
    }

    xTaskCreatePinnedToCore(tuner_task, "tuner", 4096, NULL, 5, NULL, 1);
}
