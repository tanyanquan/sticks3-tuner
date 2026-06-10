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

/* Enable/disable the M5PM1 5V boost (DCDC_5V_EN, PWR_CFG[3]). This is the
 * GROVE_5V rail, which on the StickS3 powers BOTH the IR transmitter and the
 * IR receiver module. It is OFF by default at boot, so IR TX/RX is dead until
 * this is asserted. */
esp_err_t power_5v_boost(bool on);

/* Battery charge level 0..100, or -1 if it can't be read. */
int power_battery_percent(void);

/* True when the device is on external (USB-C) power, from the PMIC PWR_SRC
 * register (5VIN present — true whether charging or just powered). Used to
 * suppress idle auto-power-off while plugged in. */
bool power_external_present(void);

/* Hard power-off via the M5PM1 SYS_CMD power-off command (clears HOLD_CFG first
 * so no rail stays latched; ESP deep-sleep backstop, wakes on KEY1). Does not
 * return. */
void power_off(void);
