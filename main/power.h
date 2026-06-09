/* M5PM1 PMIC bring-up for the StickS3 — enables the L3B peripheral rail that
 * powers the ES8311 codec and the LCD backlight. */
#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

/* Enable the L3B power rail over I2C. Must run before audio_init()/ui_init(). */
esp_err_t power_init(i2c_master_bus_handle_t bus);

/* Probe the I2C bus and log every responding 7-bit address (diagnostic). */
void power_i2c_scan(i2c_master_bus_handle_t bus);

/* Enable/mute the AW8737 speaker amplifier via the PMIC. */
esp_err_t power_speaker(bool on);

/* Battery charge level 0..100, or -1 if it can't be read. */
int power_battery_percent(void);
