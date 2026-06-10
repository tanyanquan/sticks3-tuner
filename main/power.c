/*
 * M5PM1 PMIC driver (minimal) for the M5Stack StickS3.
 *
 * The ES8311 codec (MIC/SPK) and the LCD backlight share the "L3B" power rail.
 * L3B is gated by the PMIC's own GPIO "PYG2" and is OFF at boot — on a stock
 * M5Unified firmware it is enabled during init. In bare ESP-IDF we must do it
 * ourselves, otherwise the codec never ACKs on I2C.
 *
 * The enable sequence mirrors the proven init_pmic() in
 *   github.com/78/voicestick  (firmware/components/stick_s3_board)
 * which is a StickS3 ESP-IDF project: enable the 3V3 LDO, hold it, then drive
 * the L3B switch GPIO high.
 */
#include "power.h"
#include "board.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "driver/rtc_io.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "power";

/* M5PM1 register map (subset). */
#define REG_DEVICE_ID   0x00
#define REG_PWR_CFG     0x06
#define REG_HOLD_CFG    0x07
#define REG_PWR_SRC     0x04    /* power-source status (R): [0]=5VIN [1]=5VINOUT [2]=BAT */
#define REG_SYS_CMD     0x0c    /* system command (W): KEY 0xA<<4 | CMD (01=off,10=reset) */
#define REG_GPIO_MODE   0x10
#define REG_GPIO_OUT    0x11
#define REG_GPIO_DRV    0x13
#define REG_GPIO_FUNC0  0x16
#define REG_VBAT_L      0x22
#define REG_VBAT_H      0x23

/* PWR_SRC bit0 = external 5 V input (USB-C) present. Unlike a charger STAT line
 * this is true whether charging OR just powered with a full battery (M5PM1
 * manual rev 1.9, §IV.1: PWR_SRC). */
#define PWR_SRC_5VIN      (1u << 0)

/* SYS_CMD hard power-off: KEY nibble 0xA in [7:4] + CMD 01 (power off) in [1:0]. */
#define SYS_CMD_POWEROFF  0xA1

/* The AW8737 speaker-amp MODE pin is PMIC GPIO 3 ("speaker pulse control").
 * Driving it high enables the amp; low shuts it down. (Pulsing it via REG 0x53
 * would select a higher gain mode, but a steady high is enough for a tone.) */
#define AW8737_PYG  3

#define PWR_CFG_LDO_EN     (1u << 2)
#define PWR_CFG_5V_BOOST   (1u << 3)   /* PWR_CFG[3] "5VIN/OUT": 1 = 5V boost (GROVE_5V) on */
#define HOLD_CFG_LDO_HOLD  (1u << 5)
#define L3B_BIT            (1u << BOARD_PMIC_L3B_PYG)   /* PMIC GPIO2 -> L3B */

#define PMIC_TIMEOUT_MS  100
#define PMIC_RETRIES     3

static i2c_master_dev_handle_t s_pmic;

/* The PMIC has an I2C auto-sleep feature; retry briefly to ride through a
 * wake-up NAK on the first transaction. */
static esp_err_t pmic_read(uint8_t reg, uint8_t *val)
{
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < PMIC_RETRIES; i++) {
        err = i2c_master_transmit_receive(s_pmic, &reg, 1, val, 1, PMIC_TIMEOUT_MS);
        if (err == ESP_OK) break;
    }
    return err;
}

static esp_err_t pmic_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    esp_err_t err = ESP_FAIL;
    for (int i = 0; i < PMIC_RETRIES; i++) {
        err = i2c_master_transmit(s_pmic, buf, sizeof(buf), PMIC_TIMEOUT_MS);
        if (err == ESP_OK) break;
    }
    return err;
}

/* Read-modify-write: set or clear the given bit mask. */
static esp_err_t pmic_update(uint8_t reg, uint8_t mask, bool set)
{
    uint8_t v;
    ESP_RETURN_ON_ERROR(pmic_read(reg, &v), TAG, "read 0x%02x", reg);
    v = set ? (v | mask) : (v & ~mask);
    return pmic_write(reg, v);
}

esp_err_t power_init(i2c_master_bus_handle_t bus)
{
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = BOARD_PMIC_ADDR,
        .scl_speed_hz    = 100000,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &cfg, &s_pmic), TAG, "add pmic dev");

    uint8_t id = 0;
    if (pmic_read(REG_DEVICE_ID, &id) == ESP_OK) {
        ESP_LOGI(TAG, "M5PM1 PMIC found (device id 0x%02x)", id);
    } else {
        ESP_LOGE(TAG, "M5PM1 PMIC not responding at 0x%02x — check I2C wiring", BOARD_PMIC_ADDR);
        return ESP_FAIL;
    }

    /* Enable + hold the 3V3 LDO, then turn on the L3B switch GPIO. */
    ESP_RETURN_ON_ERROR(pmic_update(REG_PWR_CFG,  PWR_CFG_LDO_EN,    true),  TAG, "ldo en");
    ESP_RETURN_ON_ERROR(pmic_update(REG_HOLD_CFG, HOLD_CFG_LDO_HOLD, true),  TAG, "ldo hold");
    ESP_RETURN_ON_ERROR(pmic_update(REG_GPIO_FUNC0, L3B_BIT, false), TAG, "pyg2 func");   /* GPIO function */
    ESP_RETURN_ON_ERROR(pmic_update(REG_GPIO_MODE,  L3B_BIT, true),  TAG, "pyg2 mode");   /* output */
    ESP_RETURN_ON_ERROR(pmic_update(REG_GPIO_DRV,   L3B_BIT, false), TAG, "pyg2 drive");  /* low drive */
    ESP_RETURN_ON_ERROR(pmic_update(REG_GPIO_OUT,   L3B_BIT, true),  TAG, "pyg2 out");    /* high -> L3B on */

    ESP_LOGI(TAG, "L3B rail enabled (codec + LCD backlight powered)");
    vTaskDelay(pdMS_TO_TICKS(100));   /* let the rail settle before codec I2C */
    return ESP_OK;
}

esp_err_t power_speaker(bool on)
{
    uint8_t bit = (1u << AW8737_PYG);
    pmic_update(REG_GPIO_FUNC0, bit, false);   /* GPIO function */
    pmic_update(REG_GPIO_MODE,  bit, true);    /* output */
    pmic_update(REG_GPIO_DRV,   bit, false);   /* low drive */
    return pmic_update(REG_GPIO_OUT, bit, on); /* high = amp on */
}

esp_err_t power_5v_boost(bool on)
{
    /* DCDC_5V_EN is a dedicated PMIC output pin (not a GPIO), driven by
     * PWR_CFG[3]. Setting it brings up the GROVE_5V rail that feeds IR TX/RX. */
    return pmic_update(REG_PWR_CFG, PWR_CFG_5V_BOOST, on);
}

bool power_external_present(void)
{
    uint8_t src = 0;
    if (pmic_read(REG_PWR_SRC, &src) != ESP_OK) {
        return false;   /* can't tell -> allow normal idle behaviour */
    }
    return (src & PWR_SRC_5VIN) != 0;   /* USB-C 5 V present (charging or full) */
}

void power_off(void)
{
    ESP_LOGW(TAG, "idle timeout -> powering off");
    power_speaker(false);

    /* Clear HOLD_CFG first: power_init holds the 3.3V LDO on (bit5), and per the
     * M5PM1 power-off flow a held rail stays up across a power-off. If the ESP is
     * fed from that LDO, a bare SYS_CMD would leave it running — so drop all
     * retention, then issue the documented hard power-off (KEY 0xA | CMD 01). The
     * device powers back on with the power button. */
    pmic_write(REG_HOLD_CFG, 0x00);
    pmic_write(REG_SYS_CMD,  SYS_CMD_POWEROFF);
    vTaskDelay(pdMS_TO_TICKS(100));

    /* Backstop: if the system is somehow still powered, fall into ESP deep sleep
     * and wake on KEY1 so we still reach a low-power state. */
    ESP_LOGW(TAG, "still powered after SYS_CMD power-off; deep sleep (wake on KEY1)");
    rtc_gpio_pullup_en((gpio_num_t)BOARD_BTN_KEY1_GPIO);
    rtc_gpio_pulldown_dis((gpio_num_t)BOARD_BTN_KEY1_GPIO);
    esp_sleep_enable_ext1_wakeup_io(1ULL << BOARD_BTN_KEY1_GPIO, ESP_EXT1_WAKEUP_ANY_LOW);
    esp_deep_sleep_start();
}

/* Rough Li-ion (1S) voltage -> percent curve. */
static int batt_pct_from_mv(int mv)
{
    static const int CURVE[][2] = {
        {4200, 100}, {4100, 90}, {4000, 80}, {3900, 65}, {3800, 50},
        {3700, 35}, {3600, 20}, {3500, 10}, {3400, 3}, {3300, 0},
    };
    int n = (int)(sizeof(CURVE) / sizeof(CURVE[0]));
    if (mv >= CURVE[0][0]) return 100;
    if (mv <= CURVE[n - 1][0]) return 0;
    for (int i = 0; i < n - 1; i++) {
        int hi_mv = CURVE[i][0], hi_p = CURVE[i][1];
        int lo_mv = CURVE[i + 1][0], lo_p = CURVE[i + 1][1];
        if (mv <= hi_mv && mv >= lo_mv) {
            return lo_p + (mv - lo_mv) * (hi_p - lo_p) / (hi_mv - lo_mv);
        }
    }
    return 0;
}

int power_battery_percent(void)
{
    uint8_t lo = 0, hi = 0;
    if (pmic_read(REG_VBAT_L, &lo) != ESP_OK || pmic_read(REG_VBAT_H, &hi) != ESP_OK) {
        return -1;
    }
    int mv = lo | (hi << 8);   /* PMIC reports battery voltage in mV */
    int pct = batt_pct_from_mv(mv);
    ESP_LOGI(TAG, "battery %d mV -> %d%%", mv, pct);
    return pct;
}

void power_i2c_scan(i2c_master_bus_handle_t bus)
{
    ESP_LOGI(TAG, "I2C scan:");
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(bus, addr, 50) == ESP_OK) {
            ESP_LOGI(TAG, "  device at 0x%02x", addr);
        }
    }
}
