/*
 * Board pin map for the M5Stack StickS3 (ESP32-S3-PICO-1-N8R8).
 * Source: official M5Stack StickS3 documentation.
 */
#pragma once

/* ---- Shared I2C0 bus (ES8311 codec 0x18, PMIC "M5PM1" 0x6e, IMU BMI270 0x68) ---- */
#define BOARD_I2C_PORT       (0)
#define BOARD_I2C_SDA_GPIO   (47)
#define BOARD_I2C_SCL_GPIO   (48)

/* ---- ES8311 audio codec on I2S0 ----
 * Verified against the working 78/voicestick firmware. NOTE: the M5 web docs
 * label these mic/speaker data pins the OPPOSITE way — the mic (codec DOUT)
 * is actually on GPIO16, not GPIO14.
 *   codec DOUT (mic ADC)  -> ESP DIN  (RX)  = GPIO16
 *   codec DIN  (speaker)  -> ESP DOUT (TX)  = GPIO14
 */
#define BOARD_I2S_PORT       (0)
#define BOARD_I2S_MCLK_GPIO  (18)
#define BOARD_I2S_BCLK_GPIO  (17)
#define BOARD_I2S_WS_GPIO    (15)
#define BOARD_I2S_DIN_GPIO   (16)   /* mic in  (codec DOUT) */
#define BOARD_I2S_DOUT_GPIO  (14)   /* speaker out (codec DIN), unused by the tuner */

/* 7-bit address. NOTE: esp_codec_dev's audio_codec_i2c_cfg_t.addr wants the
 * 8-bit form (it shifts >>1 internally) — pass ES8311_CODEC_DEFAULT_ADDR (0x30)
 * there, not this. */
#define BOARD_ES8311_ADDR    (0x18)

/* ---- Power management (M5PM1 PMIC, I2C 0x6e) ----
 * The codec (MIC/SPK) and the LCD backlight share the "L3B" power rail, which is
 * gated by the PMIC's OWN gpio "PYG2" (pin 2 on the M5PM1) — not an ESP32 GPIO.
 * L3B is off at boot (normally M5Unified turns it on), so we must enable it over
 * I2C before the ES8311 will ACK or the backlight will light. See power.c. */
#define BOARD_PMIC_ADDR      (0x6e)
#define BOARD_PMIC_L3B_PYG   (2)    /* PMIC GPIO that controls the L3B rail */

/* ---- LCD ST7789 (135x240) on SPI2 ---- */
#define BOARD_LCD_SPI_HOST   (1)    /* SPI2_HOST */
#define BOARD_LCD_MOSI_GPIO  (39)
#define BOARD_LCD_SCLK_GPIO  (40)
#define BOARD_LCD_DC_GPIO    (45)
#define BOARD_LCD_CS_GPIO    (41)
#define BOARD_LCD_RST_GPIO   (21)
#define BOARD_LCD_BL_GPIO    (38)

#define BOARD_LCD_H_RES      (135)
#define BOARD_LCD_V_RES      (240)
/* 1.14" 135x240 ST7789 panels are addressed inside a 240x320 frame buffer,
 * so a column/row gap offset is required. Tune on-device if the image shifts. */
#define BOARD_LCD_X_GAP      (52)
#define BOARD_LCD_Y_GAP      (40)
#define BOARD_LCD_BL_ON      (1)    /* backlight active level */

/* ---- Buttons (reserved for future use) ---- */
#define BOARD_BTN_KEY1_GPIO  (11)
#define BOARD_BTN_KEY2_GPIO  (12)
