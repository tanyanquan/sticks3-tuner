/*
 * Tuner UI for the M5Stack StickS3 (135x240 ST7789, SPI2) using LVGL 9.
 * The LCD + LVGL bring-up follows the IDF example
 *   examples/peripherals/lcd/spi_lcd_touch
 * minus the touch controller.
 */
#include <string.h>
#include <sys/lock.h>
#include "ui.h"
#include "board.h"
#include "power.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_st7789.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lvgl.h"

static const char *TAG = "ui";

#define LCD_PIXEL_CLOCK_HZ   (40 * 1000 * 1000)
#define LCD_CMD_BITS         8
#define LCD_PARAM_BITS       8
#define LVGL_TICK_PERIOD_MS  2
#define LVGL_BUF_LINES       40

#define COLOR_OK     lv_color_hex(0x22DD22)   /* in tune  */
#define COLOR_OFF    lv_color_hex(0xFFAA00)   /* off pitch */
#define COLOR_IDLE   lv_color_hex(0x666666)   /* no signal */
#define IN_TUNE_CENTS 5.0f

/* LVGL is not thread-safe; this lock guards all LVGL calls. */
static _lock_t s_lvgl_lock;

/* Latest reading handed in by the audio task. */
static portMUX_TYPE   s_data_mux = portMUX_INITIALIZER_UNLOCKED;
static tuner_display_t s_latest;
static bool            s_dirty;

/* Widgets. */
static lv_obj_t *s_ref_label;    /* "A=442" reference (top-left) */
static lv_obj_t *s_batt_label;   /* "84%" battery (top-right) */
static lv_obj_t *s_note_label;
static lv_obj_t *s_freq_label;
static lv_obj_t *s_track;        /* cents meter background */
static lv_obj_t *s_center_tick;  /* in-tune center mark */
static lv_obj_t *s_needle;       /* moving cents indicator */
static lv_obj_t *s_cents_label;
static lv_obj_t *s_chart;        /* scrolling cents-over-time history */
static lv_chart_series_t *s_series;
static lv_obj_t *s_emoji;        /* big music note (IR easter egg) */
static lv_obj_t *s_irmode;       /* small "IR" indicator (prank mode) */
static lv_obj_t *s_shutdown;     /* idle auto-power-off countdown overlay */

static volatile TickType_t s_emoji_until;   /* show emoji while now < this */
static volatile bool       s_ir_mode;

#define METER_HALF_PX  56        /* needle travel: cents +-50 -> +-56 px */

static esp_lcd_panel_handle_t s_panel;

/* ---- esp_lcd <-> LVGL glue ---- */

static bool flush_ready_cb(esp_lcd_panel_io_handle_t io, esp_lcd_panel_io_event_data_t *e, void *ctx)
{
    lv_display_flush_ready((lv_display_t *)ctx);
    return false;
}

static void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    esp_lcd_panel_handle_t panel = lv_display_get_user_data(disp);
    int w = area->x2 - area->x1 + 1;
    int h = area->y2 - area->y1 + 1;
    /* SPI LCD is big-endian; swap the RGB565 byte order before sending. */
    lv_draw_sw_rgb565_swap(px_map, w * h);
    esp_lcd_panel_draw_bitmap(panel, area->x1, area->y1, area->x2 + 1, area->y2 + 1, px_map);
}

static void tick_cb(void *arg)
{
    lv_tick_inc(LVGL_TICK_PERIOD_MS);
}

/* ---- Backlight (PWM) + idle dimming ---- */
#define BL_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define BL_LEDC_TIMER      LEDC_TIMER_0
#define BL_LEDC_CHANNEL    LEDC_CHANNEL_0
#define BL_PWM_FREQ_HZ     20000        /* above audible, no backlight whine */
#define BL_DUTY_MAX        255
#define BL_LEVEL_ACTIVE    100          /* % brightness in use */
#define BL_LEVEL_IDLE      8            /* % after inactivity (saves battery) */
#define BL_IDLE_TIMEOUT_MS 20000        /* dim the backlight after 20 s idle */

/* Idle auto-power-off (suppressed while on USB power, see power_external_present).
 * After SHUTDOWN_WARN_MS of inactivity a SHUTDOWN_GRACE_MS countdown appears that
 * any activity cancels; the device powers off when it elapses. Generous, because
 * "paused to talk to a stand partner" must not read as "done". */
#define SHUTDOWN_WARN_MS   120000       /* show the power-off countdown after 2 min idle */
#define SHUTDOWN_GRACE_MS   15000       /* countdown length before off (tap to cancel) */

static volatile TickType_t s_last_activity;

void ui_ping_activity(void)
{
    s_last_activity = xTaskGetTickCount();
}

void ui_show_emoji(void)
{
    s_emoji_until = xTaskGetTickCount() + pdMS_TO_TICKS(2000);
    ui_ping_activity();   /* also wake the backlight */
}

void ui_set_ir_mode(bool on)
{
    s_ir_mode = on;
}

static void backlight_set(int pct)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    int duty = pct * BL_DUTY_MAX / 100;
    if (!BOARD_LCD_BL_ON) {
        duty = BL_DUTY_MAX - duty;     /* active-low panel */
    }
    ledc_set_duty(BL_LEDC_MODE, BL_LEDC_CHANNEL, duty);
    ledc_update_duty(BL_LEDC_MODE, BL_LEDC_CHANNEL);
}

static void backlight_init(void)
{
    ledc_timer_config_t t = {
        .speed_mode = BL_LEDC_MODE,
        .timer_num = BL_LEDC_TIMER,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .freq_hz = BL_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    ledc_channel_config_t c = {
        .speed_mode = BL_LEDC_MODE,
        .channel = BL_LEDC_CHANNEL,
        .timer_sel = BL_LEDC_TIMER,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = BOARD_LCD_BL_GPIO,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&c));
    backlight_set(0);
}

/* ---- Display + panel ---- */

static esp_err_t lcd_init(lv_display_t **out_disp)
{
    /* Backlight (PWM) off while we configure. */
    backlight_init();

    spi_bus_config_t bus = {
        .sclk_io_num = BOARD_LCD_SCLK_GPIO,
        .mosi_io_num = BOARD_LCD_MOSI_GPIO,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = BOARD_LCD_H_RES * LVGL_BUF_LINES * sizeof(uint16_t),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(BOARD_LCD_SPI_HOST, &bus, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = BOARD_LCD_DC_GPIO,
        .cs_gpio_num = BOARD_LCD_CS_GPIO,
        .pclk_hz = LCD_PIXEL_CLOCK_HZ,
        .lcd_cmd_bits = LCD_CMD_BITS,
        .lcd_param_bits = LCD_PARAM_BITS,
        .spi_mode = 0,
        .trans_queue_depth = 10,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)BOARD_LCD_SPI_HOST, &io_cfg, &io));

    esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = BOARD_LCD_RST_GPIO,
        /* BGR matches the ST7789 example default; flip to *_RGB if red/blue
         * look swapped on your unit. */
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io, &panel_cfg, &s_panel));

    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));
    /* The following geometry settings are panel-specific for the 1.14" 135x240
     * module — adjust on-device if the image is shifted, mirrored or colour
     * inverted. */
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(s_panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(s_panel, false));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(s_panel, false, false));
    ESP_ERROR_CHECK(esp_lcd_panel_set_gap(s_panel, BOARD_LCD_X_GAP, BOARD_LCD_Y_GAP));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));

    /* LVGL display. */
    lv_init();
    lv_display_t *disp = lv_display_create(BOARD_LCD_H_RES, BOARD_LCD_V_RES);
    lv_display_set_user_data(disp, s_panel);
    lv_display_set_color_format(disp, LV_COLOR_FORMAT_RGB565);

    size_t buf_sz = BOARD_LCD_H_RES * LVGL_BUF_LINES * sizeof(uint16_t);
    void *buf1 = spi_bus_dma_memory_alloc(BOARD_LCD_SPI_HOST, buf_sz, 0);
    void *buf2 = spi_bus_dma_memory_alloc(BOARD_LCD_SPI_HOST, buf_sz, 0);
    assert(buf1 && buf2);
    lv_display_set_buffers(disp, buf1, buf2, buf_sz, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(disp, flush_cb);

    /* Register flush-ready callback from the panel-io transfer-done event. */
    esp_lcd_panel_io_callbacks_t cbs = { .on_color_trans_done = flush_ready_cb };
    ESP_ERROR_CHECK(esp_lcd_panel_io_register_event_callbacks(io, &cbs, disp));

    /* LVGL tick source. */
    const esp_timer_create_args_t tick_args = {
        .callback = tick_cb,
        .name = "lvgl_tick",
    };
    esp_timer_handle_t tick;
    ESP_ERROR_CHECK(esp_timer_create(&tick_args, &tick));
    ESP_ERROR_CHECK(esp_timer_start_periodic(tick, LVGL_TICK_PERIOD_MS * 1000));

    backlight_set(BL_LEVEL_ACTIVE);
    *out_disp = disp;
    return ESP_OK;
}

/* ---- Tuner screen ---- */

/* A flat-styled rectangle used for the meter track / tick / needle. */
static lv_obj_t *make_bar(lv_obj_t *parent, int w, int h, uint32_t color)
{
    lv_obj_t *o = lv_obj_create(parent);
    lv_obj_remove_style_all(o);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_radius(o, h / 2, 0);
    lv_obj_set_style_bg_color(o, lv_color_hex(color), 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    return o;
}

static void build_screen(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    /* A4 reference (KEY2), top-left. */
    s_ref_label = lv_label_create(scr);
    lv_obj_set_style_text_color(s_ref_label, lv_color_hex(0xAAAAAA), 0);
    lv_label_set_text(s_ref_label, "A=442");
    lv_obj_align(s_ref_label, LV_ALIGN_TOP_LEFT, 4, 4);

    /* Battery level, top-right. */
    s_batt_label = lv_label_create(scr);
    lv_obj_set_style_text_color(s_batt_label, lv_color_hex(0xAAAAAA), 0);
    lv_label_set_text(s_batt_label, "");
    lv_obj_align(s_batt_label, LV_ALIGN_TOP_RIGHT, -4, 4);

    /* Big note name. */
    s_note_label = lv_label_create(scr);
    lv_obj_set_style_text_font(s_note_label, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(s_note_label, COLOR_IDLE, 0);
    lv_label_set_text(s_note_label, "--");
    lv_obj_align(s_note_label, LV_ALIGN_TOP_MID, 0, 34);

    s_freq_label = lv_label_create(scr);
    lv_obj_set_style_text_color(s_freq_label, lv_color_white(), 0);
    lv_label_set_text(s_freq_label, "");
    lv_obj_align(s_freq_label, LV_ALIGN_TOP_MID, 0, 90);

    /* Cents meter: track + center tick + moving needle, with b / # end cues. */
    s_track = make_bar(scr, 2 * METER_HALF_PX + 8, 6, 0x333333);
    lv_obj_align(s_track, LV_ALIGN_TOP_MID, 0, 118);

    s_center_tick = make_bar(scr, 2, 16, 0x888888);
    lv_obj_align(s_center_tick, LV_ALIGN_TOP_MID, 0, 113);

    s_needle = make_bar(scr, 5, 18, 0x666666);
    lv_obj_align(s_needle, LV_ALIGN_TOP_MID, 0, 112);

    lv_obj_t *flat = lv_label_create(scr);
    lv_obj_set_style_text_color(flat, lv_color_hex(0x888888), 0);
    lv_label_set_text(flat, "b");
    lv_obj_align(flat, LV_ALIGN_TOP_LEFT, 6, 96);   /* above the needle (top at y=112) */

    lv_obj_t *sharp = lv_label_create(scr);
    lv_obj_set_style_text_color(sharp, lv_color_hex(0x888888), 0);
    lv_label_set_text(sharp, "#");
    lv_obj_align(sharp, LV_ALIGN_TOP_RIGHT, -6, 96);   /* above the needle (top at y=112) */

    s_cents_label = lv_label_create(scr);
    lv_obj_set_style_text_color(s_cents_label, lv_color_white(), 0);
    lv_label_set_text(s_cents_label, "");
    lv_obj_align(s_cents_label, LV_ALIGN_TOP_MID, 0, 138);

    /* Scrolling cents-over-time history. */
    s_chart = lv_chart_create(scr);
    lv_obj_set_size(s_chart, 125, 76);
    lv_obj_set_scrollbar_mode(s_chart, LV_SCROLLBAR_MODE_OFF);
    lv_obj_align(s_chart, LV_ALIGN_BOTTOM_MID, 0, -2);
    lv_chart_set_type(s_chart, LV_CHART_TYPE_LINE);
    lv_chart_set_range(s_chart, LV_CHART_AXIS_PRIMARY_Y, -50, 50);
    lv_chart_set_point_count(s_chart, 64);
    lv_chart_set_update_mode(s_chart, LV_CHART_UPDATE_MODE_SHIFT);
    lv_chart_set_div_line_count(s_chart, 3, 0);   /* middle line ~ 0 cents */
    lv_obj_set_style_bg_color(s_chart, lv_color_hex(0x101010), 0);
    lv_obj_set_style_border_color(s_chart, lv_color_hex(0x444444), 0);
    lv_obj_set_style_width(s_chart, 0, LV_PART_INDICATOR);   /* hide point dots */
    lv_obj_set_style_height(s_chart, 0, LV_PART_INDICATOR);
    s_series = lv_chart_add_series(s_chart, lv_color_hex(0x33AAFF), LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_all_value(s_chart, s_series, LV_CHART_POINT_NONE);

    /* IR easter egg: big music-note overlay (hidden) + small "IR" indicator. */
    s_emoji = lv_label_create(scr);
    lv_obj_set_style_text_font(s_emoji, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(s_emoji, lv_color_hex(0x33DDFF), 0);
    lv_obj_set_style_bg_color(s_emoji, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_emoji, LV_OPA_80, 0);
    lv_obj_set_style_pad_all(s_emoji, 14, 0);
    lv_obj_set_style_radius(s_emoji, 10, 0);
    lv_label_set_text(s_emoji, LV_SYMBOL_AUDIO);
    lv_obj_align(s_emoji, LV_ALIGN_CENTER, 0, 0);
    lv_obj_add_flag(s_emoji, LV_OBJ_FLAG_HIDDEN);

    s_irmode = lv_label_create(scr);
    lv_obj_set_style_text_color(s_irmode, lv_color_hex(0xFF55FF), 0);
    lv_label_set_text(s_irmode, "IR");
    lv_obj_align(s_irmode, LV_ALIGN_TOP_MID, 0, 4);
    lv_obj_add_flag(s_irmode, LV_OBJ_FLAG_HIDDEN);

    /* Idle auto-power-off countdown (hidden until the warning window). */
    s_shutdown = lv_label_create(scr);
    lv_obj_set_width(s_shutdown, BOARD_LCD_H_RES - 8);
    lv_label_set_long_mode(s_shutdown, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_align(s_shutdown, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_color(s_shutdown, lv_color_hex(0xFFCC33), 0);
    lv_obj_set_style_bg_color(s_shutdown, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(s_shutdown, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(s_shutdown, 8, 0);
    lv_obj_set_style_radius(s_shutdown, 8, 0);
    lv_obj_set_style_border_color(s_shutdown, lv_color_hex(0xFFCC33), 0);
    lv_obj_set_style_border_width(s_shutdown, 1, 0);
    lv_label_set_text(s_shutdown, "");
    lv_obj_align(s_shutdown, LV_ALIGN_CENTER, 0, 0);
    lv_obj_add_flag(s_shutdown, LV_OBJ_FLAG_HIDDEN);
}

static void apply(const tuner_display_t *d)
{
    lv_label_set_text_fmt(s_ref_label, "A=%d", d->ref_hz);
    if (d->batt_pct >= 0) {
        lv_label_set_text_fmt(s_batt_label, "%d%%", d->batt_pct);
        lv_color_t bc = d->batt_pct > 50 ? lv_color_hex(0x22DD22)
                      : d->batt_pct > 20 ? lv_color_hex(0xFFAA00)
                      : lv_color_hex(0xFF3333);
        lv_obj_set_style_text_color(s_batt_label, bc, 0);
    } else {
        lv_label_set_text(s_batt_label, "");
    }

    if (!d->voiced) {
        lv_label_set_text(s_note_label, "--");
        lv_obj_set_style_text_color(s_note_label, COLOR_IDLE, 0);
        lv_label_set_text(s_freq_label, "");
        lv_label_set_text(s_cents_label, "listening");
        lv_obj_align(s_needle, LV_ALIGN_TOP_MID, 0, 112);
        lv_obj_set_style_bg_color(s_needle, COLOR_IDLE, 0);
        lv_chart_set_next_value(s_chart, s_series, LV_CHART_POINT_NONE);   /* gap */
        return;
    }

    bool in_tune = (d->cents > -IN_TUNE_CENTS && d->cents < IN_TUNE_CENTS);
    lv_color_t c = in_tune ? COLOR_OK : COLOR_OFF;

    lv_label_set_text_fmt(s_note_label, "%s%d", d->note, d->octave);
    lv_obj_set_style_text_color(s_note_label, c, 0);

    /* LVGL's built-in printf has no %f support — format the float by hand. */
    int hz10 = (int)(d->freq_hz * 10.0f + 0.5f);
    lv_label_set_text_fmt(s_freq_label, "%d.%d Hz", hz10 / 10, hz10 % 10);

    lv_label_set_text_fmt(s_cents_label, "%+d cents", (int)d->cents);

    /* Needle: map cents [-50,50] to +-METER_HALF_PX, colour by in-tune. */
    float cc = d->cents;
    if (cc > 50.0f)  cc = 50.0f;
    if (cc < -50.0f) cc = -50.0f;
    int offset_x = (int)(cc / 50.0f * METER_HALF_PX);
    lv_obj_align(s_needle, LV_ALIGN_TOP_MID, offset_x, 112);
    lv_obj_set_style_bg_color(s_needle, c, 0);

    /* Append to the scrolling history. */
    lv_chart_set_next_value(s_chart, s_series, (int32_t)d->cents);
}

static void lvgl_task(void *arg)
{
    uint32_t delay = 10;
    int  bl_cur = -1;
    bool shutdown_shown = false;
    bool external = false;
    TickType_t last_ext_poll = 0;

    while (1) {
        TickType_t now  = xTaskGetTickCount();
        TickType_t idle = now - s_last_activity;

        /* External-power (PMIC charge) state is an I2C read — poll it ~1 Hz and
         * cache, rather than every LVGL frame. */
        if (now - last_ext_poll >= pdMS_TO_TICKS(1000)) {
            external = power_external_present();
            last_ext_poll = now;
        }

        /* Idle auto-power-off, suppressed while on USB power. The final
         * SHUTDOWN_WARN_MS show a countdown that any activity (ui_ping_activity)
         * cancels by resetting s_last_activity. */
        bool warn = !external && idle >= pdMS_TO_TICKS(SHUTDOWN_WARN_MS);
        bool kill = !external && idle >= pdMS_TO_TICKS(SHUTDOWN_WARN_MS + SHUTDOWN_GRACE_MS);

        _lock_acquire(&s_lvgl_lock);

        /* Pull in the newest reading, if any. */
        tuner_display_t local;
        bool have = false;
        portENTER_CRITICAL(&s_data_mux);
        if (s_dirty) {
            local = s_latest;
            s_dirty = false;
            have = true;
        }
        portEXIT_CRITICAL(&s_data_mux);
        if (have) {
            apply(&local);
        }

        /* IR easter-egg overlays (toggled by other tasks via volatiles). */
        static bool emoji_shown = false, irmode_shown = false;
        bool want_emoji = (int32_t)(xTaskGetTickCount() - s_emoji_until) < 0;
        if (want_emoji != emoji_shown) {
            emoji_shown = want_emoji;
            if (want_emoji) lv_obj_clear_flag(s_emoji, LV_OBJ_FLAG_HIDDEN);
            else            lv_obj_add_flag(s_emoji, LV_OBJ_FLAG_HIDDEN);
        }
        if (s_ir_mode != irmode_shown) {
            irmode_shown = s_ir_mode;
            if (s_ir_mode) lv_obj_clear_flag(s_irmode, LV_OBJ_FLAG_HIDDEN);
            else           lv_obj_add_flag(s_irmode, LV_OBJ_FLAG_HIDDEN);
        }

        /* Shutdown countdown overlay. */
        if (warn && !kill) {
            uint32_t rem_ms = (pdMS_TO_TICKS(SHUTDOWN_WARN_MS + SHUTDOWN_GRACE_MS) - idle) * portTICK_PERIOD_MS;
            int secs = (int)((rem_ms + 999) / 1000);
            if (secs < 1) secs = 1;
            if (secs > SHUTDOWN_GRACE_MS / 1000) secs = SHUTDOWN_GRACE_MS / 1000;
            lv_label_set_text_fmt(s_shutdown, "Powering off in %ds\ntap to keep awake", secs);
            if (!shutdown_shown) {
                lv_obj_clear_flag(s_shutdown, LV_OBJ_FLAG_HIDDEN);
                shutdown_shown = true;
            }
        } else if (shutdown_shown) {
            lv_obj_add_flag(s_shutdown, LV_OBJ_FLAG_HIDDEN);
            shutdown_shown = false;
        }

        delay = lv_timer_handler();
        _lock_release(&s_lvgl_lock);

        /* Backlight: full during the countdown so the warning is readable, dim
         * after BL_IDLE_TIMEOUT_MS of inactivity otherwise (biggest saver). */
        int want = (warn || idle <= pdMS_TO_TICKS(BL_IDLE_TIMEOUT_MS))
                       ? BL_LEVEL_ACTIVE : BL_LEVEL_IDLE;
        if (want != bl_cur) {
            bl_cur = want;
            backlight_set(want);
        }

        if (kill) {
            backlight_set(0);
            power_off();          /* cuts the rail / deep-sleeps; does not return */
        }

        if (delay == LV_NO_TIMER_READY || delay > 50) {
            delay = 50;
        } else if (delay < 5) {
            delay = 5;
        }
        vTaskDelay(pdMS_TO_TICKS(delay));
    }
}

esp_err_t ui_init(void)
{
    s_last_activity = xTaskGetTickCount();
    lv_display_t *disp = NULL;
    ESP_ERROR_CHECK(lcd_init(&disp));
    build_screen();
    xTaskCreatePinnedToCore(lvgl_task, "lvgl", 6144, NULL, 2, NULL, 0);
    ESP_LOGI(TAG, "ui ready");
    return ESP_OK;
}

void ui_set(const tuner_display_t *d)
{
    portENTER_CRITICAL(&s_data_mux);
    s_latest = *d;
    s_dirty = true;
    portEXIT_CRITICAL(&s_data_mux);
}
