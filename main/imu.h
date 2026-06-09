/* BMI270 IMU: tilt -> playback-note selector (jog by tilt angle). */
#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

/* Bring up the BMI270 and start the tilt task. Non-fatal if it fails. */
esp_err_t imu_start(i2c_master_bus_handle_t bus);

/* Enable/disable tilt scrolling (only active while KEY1 is held). */
void imu_set_active(bool on);

/* Currently selected playback note (MIDI number; A4 = 69). */
int imu_selected_midi(void);
