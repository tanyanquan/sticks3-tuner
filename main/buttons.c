/*
 * Front (KEY1) and side (KEY2) buttons on the M5Stack StickS3.
 *
 * Normal mode:
 *   KEY1 (front) - hold to play the tilt-selected note out the speaker
 *   KEY2 (side)  - toggle the A4 reference (442 / 440)
 *
 * Easter egg: 5 quick KEY1 presses while the detected note is F4 enter a
 * "prank" mode where KEY1 transmits an IR signature (nearby tuners flash a
 * music note) and KEY2 exits.
 */
#include "buttons.h"
#include "board.h"
#include "note.h"
#include "audio.h"
#include "imu.h"
#include "ui.h"
#include "power.h"
#include "ir.h"
#include "tuner.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define POLL_MS       20
#define AMP_HOLD_MS   3000   /* keep amp on this long after the last tone */
#define AMP_SETTLE_MS 220    /* silence after enabling amp, before the tone */
#define EGG_WINDOW_MS 700    /* max gap between the quick presses */
#define EGG_PRESSES   5
#define F4_MIDI       65

static const int PRESETS[] = { 442, 440 };   /* KEY2 toggles between these */
#define N_PRESETS  (int)(sizeof(PRESETS) / sizeof(PRESETS[0]))
static int s_idx = 0;     /* start at 442 */

static const char *TAG = "buttons";

enum { MODE_NORMAL, MODE_SPECIAL };

static void buttons_task(void *arg)
{
    bool prev1 = false, prev2 = false;
    bool playing = false, amp_on = false;
    TickType_t amp_off_at = 0, amp_ready_at = 0;
    int  mode = MODE_NORMAL;
    int  tap_count = 0;
    TickType_t last_press = 0;

    while (1) {
        TickType_t now = xTaskGetTickCount();
        bool k1 = (gpio_get_level(BOARD_BTN_KEY1_GPIO) == 0);   /* active low */
        bool k2 = (gpio_get_level(BOARD_BTN_KEY2_GPIO) == 0);
        bool k1_press = k1 && !prev1;
        bool k2_press = k2 && !prev2;
        bool k1_rel   = !k1 && prev1;
        prev1 = k1;
        prev2 = k2;

        if (k1 || k2) {
            ui_ping_activity();
        }

        /* Lazy amp disable (applies in any mode). */
        if (amp_on && !k1 && amp_off_at && (int32_t)(now - amp_off_at) >= 0) {
            power_speaker(false);
            amp_on = false;
            amp_off_at = 0;
        }

        /* ---- Special "prank" mode: KEY1 transmits, KEY2 exits. ---- */
        if (mode == MODE_SPECIAL) {
            if (k1_press) {
                ir_send_signature();   /* receivers flash the emoji, not us */
                ESP_LOGI(TAG, "IR signature sent");
            }
            if (k2_press) {
                mode = MODE_NORMAL;
                ui_set_ir_mode(false);
                ESP_LOGI(TAG, "exit IR mode");
            }
            vTaskDelay(pdMS_TO_TICKS(POLL_MS));
            continue;
        }

        /* ---- Normal mode ---- */
        if (k2_press) {
            s_idx = (s_idx + 1) % N_PRESETS;
            note_set_a4((float)PRESETS[s_idx]);
            ESP_LOGI(TAG, "A4 = %d Hz", PRESETS[s_idx]);
        }

        /* KEY1 press: count quick presses; 5 in a row while on F4 -> prank mode. */
        if (k1_press) {
            amp_off_at = 0;   /* cancel pending amp disable */
            if ((int32_t)(now - last_press) < pdMS_TO_TICKS(EGG_WINDOW_MS)) {
                tap_count++;
            } else {
                tap_count = 1;
            }
            last_press = now;
            if (tap_count >= EGG_PRESSES && tuner_detected_midi() == F4_MIDI) {
                tap_count = 0;
                mode = MODE_SPECIAL;
                ui_set_ir_mode(true);
                if (playing) { imu_set_active(false); audio_tone_stop(); playing = false; }
                if (amp_on) { amp_off_at = now + pdMS_TO_TICKS(AMP_HOLD_MS); }  /* lazy off */
                ESP_LOGI(TAG, "** IR PRANK MODE ** (KEY1 = send, KEY2 = exit)");
                vTaskDelay(pdMS_TO_TICKS(POLL_MS));
                continue;
            }
        }

        /* KEY1 hold -> play the selected note once the amp has settled. Quick
         * taps release before the settle, so they make no tone. */
        if (k1 && !playing) {
            if (!amp_on) {
                power_speaker(true);
                amp_on = true;
                amp_ready_at = now + pdMS_TO_TICKS(AMP_SETTLE_MS);
            }
            if ((int32_t)(now - amp_ready_at) >= 0) {
                if (audio_tone_start(note_midi_to_freq(imu_selected_midi())) == ESP_OK) {
                    playing = true;
                    imu_set_active(true);
                }
            }
        }

        if (k1_rel) {
            if (playing) { imu_set_active(false); audio_tone_stop(); playing = false; }
            if (amp_on) { amp_off_at = now + pdMS_TO_TICKS(AMP_HOLD_MS); }
        }

        if (k1 && playing) {
            audio_tone_set_freq(note_midi_to_freq(imu_selected_midi()));
            audio_tone_feed();          /* blocks ~16 ms, paces the loop */
        } else {
            vTaskDelay(pdMS_TO_TICKS(POLL_MS));
        }
    }
}

void buttons_start(void)
{
    gpio_config_t io = {
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pin_bit_mask = (1ULL << BOARD_BTN_KEY1_GPIO) | (1ULL << BOARD_BTN_KEY2_GPIO),
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    xTaskCreate(buttons_task, "buttons", 4096, NULL, 4, NULL);
}
