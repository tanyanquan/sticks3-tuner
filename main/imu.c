/*
 * BMI270 IMU as a "jog by tilt" control for the playback note.
 *
 * Tilt the stick and hold it: the selected note scrolls semitone by semitone,
 * faster the more you tilt; level it out to stop. This is velocity control off
 * the accelerometer's gravity vector (no gyro integration / drift).
 *
 * KEY1 plays whatever note is selected here. The on-screen ">A4" (top-right)
 * shows the selection.
 *
 * The tilt axis/sign below are a best guess for the StickS3 orientation; the
 * task logs raw accel + the selection ~1x/s so they can be calibrated.
 */
#include <math.h>
#include "imu.h"
#include "board.h"
#include "note.h"
#include "ui.h"
#include "bmi270.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define IMU_ADDR      0x68
#define POLL_MS       20
#define DEADZONE_G    0.12f    /* ignore tilt below this (~7 deg) */
#define FULL_G        0.65f    /* tilt for max scroll speed (~40 deg) */
#define MAX_RATE      5.0f     /* semitones/sec at full tilt */
#define MIDI_MIN      62       /* D4  */
#define MIDI_MAX      86       /* D6  */

static const char *TAG = "imu";

static bmi270_handle_t *s_dev;
static volatile int     s_midi   = 69;   /* A4 */
static volatile bool    s_active = false;
static float            s_pos    = 69.0f;

int imu_selected_midi(void)
{
    return s_midi;
}

void imu_set_active(bool on)
{
    s_active = on;
}

static void imu_task(void *arg)
{
    const float dt = POLL_MS / 1000.0f;
    int dbg = 0;
    float pax = 0, pay = 0, paz = 0;

    while (1) {
        float ax = 0, ay = 0, az = 0;
        if (bmi270_get_acce_data(s_dev, &ax, &ay, &az) == ESP_OK) {
            /* Wake the backlight on any handling/movement. */
            if (fabsf(ax - pax) + fabsf(ay - pay) + fabsf(az - paz) > 0.10f) {
                ui_ping_activity();
            }
            pax = ax; pay = ay; paz = az;

            /* Only scroll while KEY1 is held (avoids drift during handling). */
            float rate = 0.0f;
            if (s_active) {
                /* Y axis is the tilt axis on this unit. Flip the sign if up/down
                 * is reversed. */
                float tilt = ay;
                float mag = fabsf(tilt);
                if (mag > DEADZONE_G) {
                    float t = (mag - DEADZONE_G) / (FULL_G - DEADZONE_G);
                    if (t > 1.0f) t = 1.0f;
                    rate = t * MAX_RATE * (tilt < 0.0f ? 1.0f : -1.0f);
                }
            }

            s_pos += rate * dt;
            if (s_pos < MIDI_MIN) s_pos = MIDI_MIN;
            if (s_pos > MIDI_MAX) s_pos = MIDI_MAX;
            s_midi = (int)(s_pos + 0.5f);

            if (++dbg >= 50) {   /* ~1 Hz */
                dbg = 0;
                note_t n = note_from_midi(s_midi);
                ESP_LOGI(TAG, "accel x=%.2f y=%.2f z=%.2f | play %s%d",
                         ax, ay, az, n.name, n.octave);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(POLL_MS));
    }
}

esp_err_t imu_start(i2c_master_bus_handle_t bus)
{
    bmi270_driver_config_t dcfg = {
        .addr = IMU_ADDR,
        .interface = BMI270_USE_I2C,
        .i2c_bus = bus,
    };
    esp_err_t err = bmi270_create(&dcfg, &s_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bmi270_create failed: %d", err);
        return err;
    }
    bmi270_config_t mcfg = {
        .acce_odr   = BMI270_ACC_ODR_100_HZ,
        .acce_range = BMI270_ACC_RANGE_2_G,
        .gyro_odr   = BMI270_GYR_ODR_100_HZ,
        .gyro_range = BMI270_GYR_RANGE_2000_DPS,
    };
    err = bmi270_start(s_dev, &mcfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bmi270_start failed: %d", err);
        return err;
    }
    xTaskCreate(imu_task, "imu", 4096, NULL, 3, NULL);
    ESP_LOGI(TAG, "IMU ready (tilt to scroll playback note)");
    return ESP_OK;
}
