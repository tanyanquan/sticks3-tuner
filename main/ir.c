/*
 * IR transceiver for the prank easter egg.
 *
 * StickS3 IR: TX = GPIO46, RX = GPIO42 (a demodulating 38 kHz receiver).
 * Uses NEC framing (RMT) with a private address/command as the "signature".
 * RX runs continuously; a matching frame triggers the on-screen music emoji.
 */
#include "ir.h"
#include "ui.h"
#include "power.h"
#include "ir_nec_encoder.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_check.h"
#include "esp_log.h"

#define IR_RESOLUTION_HZ   1000000   /* 1 MHz, 1 tick = 1 us */
#define IR_TX_GPIO         46
#define IR_RX_GPIO         42
#define DECODE_MARGIN      200

/* Private signature ("MUSI") — unlikely to collide with a real remote. */
#define SIG_ADDR           0x4D55
#define SIG_CMD            0x5349

/* NEC timing spec (us). */
#define NEC_LEADING_0  9000
#define NEC_LEADING_1  4500
#define NEC_ZERO_0     560
#define NEC_ZERO_1     560
#define NEC_ONE_0      560
#define NEC_ONE_1      1690

static const char *TAG = "ir";

static rmt_channel_handle_t s_tx;
static rmt_channel_handle_t s_rx;
static rmt_encoder_handle_t s_encoder;
static QueueHandle_t        s_rx_queue;
static rmt_symbol_word_t    s_raw[64];
static rmt_receive_config_t s_rx_cfg;

static inline bool in_range(uint32_t d, uint32_t spec)
{
    return d < (spec + DECODE_MARGIN) && d > (spec - DECODE_MARGIN);
}

static bool parse_bit(rmt_symbol_word_t *s, bool one)
{
    return one ? (in_range(s->duration0, NEC_ONE_0) && in_range(s->duration1, NEC_ONE_1))
               : (in_range(s->duration0, NEC_ZERO_0) && in_range(s->duration1, NEC_ZERO_1));
}

static bool parse_frame(rmt_symbol_word_t *syms, uint16_t *addr, uint16_t *cmd)
{
    rmt_symbol_word_t *cur = syms;
    if (!(in_range(cur->duration0, NEC_LEADING_0) && in_range(cur->duration1, NEC_LEADING_1))) {
        return false;
    }
    cur++;
    uint16_t a = 0, c = 0;
    for (int i = 0; i < 16; i++, cur++) {
        if (parse_bit(cur, true))       a |= (1 << i);
        else if (parse_bit(cur, false)) a &= ~(1 << i);
        else return false;
    }
    for (int i = 0; i < 16; i++, cur++) {
        if (parse_bit(cur, true))       c |= (1 << i);
        else if (parse_bit(cur, false)) c &= ~(1 << i);
        else return false;
    }
    *addr = a;
    *cmd = c;
    return true;
}

static bool rx_done_cb(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t *edata, void *user)
{
    BaseType_t hp = pdFALSE;
    xQueueSendFromISR((QueueHandle_t)user, edata, &hp);
    return hp == pdTRUE;
}

static void ir_rx_task(void *arg)
{
    rmt_rx_done_event_data_t rx;
    ESP_ERROR_CHECK(rmt_receive(s_rx, s_raw, sizeof(s_raw), &s_rx_cfg));
    while (1) {
        if (xQueueReceive(s_rx_queue, &rx, portMAX_DELAY) == pdPASS) {
            uint16_t addr = 0, cmd = 0;
            if (rx.num_symbols == 34 && parse_frame(rx.received_symbols, &addr, &cmd)) {
                if (addr == SIG_ADDR && cmd == SIG_CMD) {
                    ESP_LOGI(TAG, "signature received -> emoji!");
                    ui_show_emoji();
                }
            }
            ESP_ERROR_CHECK(rmt_receive(s_rx, s_raw, sizeof(s_raw), &s_rx_cfg));
        }
    }
}

void ir_send_signature(void)
{
    if (!s_tx || !s_encoder) {
        ESP_LOGW(TAG, "IR TX not initialised (ir_init failed?) — nothing sent");
        return;
    }
    ir_nec_scan_code_t code = { .address = SIG_ADDR, .command = SIG_CMD };
    rmt_transmit_config_t tx_cfg = { .loop_count = 0 };
    esp_err_t err = rmt_transmit(s_tx, s_encoder, &code, sizeof(code), &tx_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_transmit failed: %s", esp_err_to_name(err));
    }
}

esp_err_t ir_init(void)
{
    /* The IR transceiver (both TX LED and RX module) is powered from the
     * GROVE_5V rail, which is the PMIC's 5V boost — OFF by default at boot.
     * Without this, GPIO46 toggles a driver into a dead LED and the RX module
     * is unpowered, so nothing transmits or receives. */
    ESP_RETURN_ON_ERROR(power_5v_boost(true), TAG, "5V boost (GROVE_5V) for IR");

    /* M5 docs: the speaker amp must be OFF for the IR receiver to work (they
     * share the daughterboard / 5V rail). The amp is only switched on while a
     * tone plays, but make the idle/listening state deterministic here. */
    power_speaker(false);

    /* RX channel. */
    rmt_rx_channel_config_t rx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = IR_RESOLUTION_HZ,
        .mem_block_symbols = 64,
        .gpio_num = IR_RX_GPIO,
    };
    ESP_RETURN_ON_ERROR(rmt_new_rx_channel(&rx_cfg, &s_rx), TAG, "rx channel");

    s_rx_queue = xQueueCreate(2, sizeof(rmt_rx_done_event_data_t));
    rmt_rx_event_callbacks_t cbs = { .on_recv_done = rx_done_cb };
    ESP_RETURN_ON_ERROR(rmt_rx_register_event_callbacks(s_rx, &cbs, s_rx_queue), TAG, "rx cbs");
    s_rx_cfg.signal_range_min_ns = 1250;
    s_rx_cfg.signal_range_max_ns = 12000000;

    /* TX channel + 38 kHz carrier + NEC encoder. */
    rmt_tx_channel_config_t tx_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = IR_RESOLUTION_HZ,
        .mem_block_symbols = 64,
        .trans_queue_depth = 4,
        .gpio_num = IR_TX_GPIO,
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&tx_cfg, &s_tx), TAG, "tx channel");
    rmt_carrier_config_t carrier = { .duty_cycle = 0.33, .frequency_hz = 38000 };
    ESP_RETURN_ON_ERROR(rmt_apply_carrier(s_tx, &carrier), TAG, "carrier");
    ir_nec_encoder_config_t enc_cfg = { .resolution = IR_RESOLUTION_HZ };
    ESP_RETURN_ON_ERROR(rmt_new_ir_nec_encoder(&enc_cfg, &s_encoder), TAG, "encoder");

    ESP_RETURN_ON_ERROR(rmt_enable(s_tx), TAG, "tx enable");
    ESP_RETURN_ON_ERROR(rmt_enable(s_rx), TAG, "rx enable");

    /* The RMT driver leaves the RX pad without a pull. The daughterboard IR
     * receiver doesn't drive GPIO42 hard enough on its own, so without a
     * pull-up the line floats and the RMT receiver sees no edges (no rx-done
     * events at all). Force the internal pull-up so it idles high and the
     * demodulator can pull it low on a carrier burst. */
    gpio_set_pull_mode((gpio_num_t)IR_RX_GPIO, GPIO_PULLUP_ONLY);

    xTaskCreate(ir_rx_task, "ir_rx", 4096, NULL, 4, NULL);
    ESP_LOGI(TAG, "IR ready (TX %d, RX %d)", IR_TX_GPIO, IR_RX_GPIO);
    return ESP_OK;
}
