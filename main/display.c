#include "display.h"

#include <stdio.h>

#include "board_config.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_st7796.h"
#include "esp_lcd_touch_ft5x06.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "sdcard.h"
#include "wardrive.h"

static const char *TAG = "display";

/*
 * LVGL is driven directly here rather than through esp_lvgl_port: that
 * component still compiles its MIPI-DSI path against a callback field that
 * IDF 6.1 renamed, and this build is SPI-only, so the port layer would add a
 * version coupling for nothing. Everything below is plain LVGL 9 + esp_lcd.
 */

static esp_lcd_panel_handle_t  s_panel;
static esp_lcd_touch_handle_t  s_touch;
static lv_display_t           *s_disp;

static lv_obj_t *s_lbl_wifi, *s_lbl_ble, *s_lbl_sweep, *s_lbl_gps,
                *s_lbl_sd, *s_lbl_time, *s_lbl_file, *s_btn_lbl;

/* Right-hand "LIVE" column: newest discoveries + a tiny activity readout. */
static lv_obj_t *s_lbl_feed, *s_lbl_act;
static uint32_t  s_feed_seq = UINT32_MAX;   /* force a first paint */

#define LVGL_BUF_LINES 40
#define LVGL_TICK_MS   2

/* ---------------- LVGL plumbing ---------------- */

/* The panel's SPI transfer is asynchronous; tell LVGL the flush finished only
 * once the bytes are actually out. */
static bool on_color_done(esp_lcd_panel_io_handle_t io,
                          esp_lcd_panel_io_event_data_t *edata, void *ctx)
{
    (void)io; (void)edata;
    lv_display_flush_ready((lv_display_t *)ctx);
    return false;
}

static void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    /* LVGL renders RGB565 little-endian; the ST7796 wants big-endian. */
    lv_draw_sw_rgb565_swap(px_map, lv_area_get_size(area));
    esp_lcd_panel_draw_bitmap(s_panel, area->x1, area->y1,
                              area->x2 + 1, area->y2 + 1, px_map);
    /* flush_ready is called from on_color_done() above. */
    (void)disp;
}

static void touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    uint16_t x = 0, y = 0, strength = 0;
    uint8_t  count = 0;

    if (!s_touch) { data->state = LV_INDEV_STATE_RELEASED; return; }

    esp_lcd_touch_read_data(s_touch);
    bool pressed = esp_lcd_touch_get_coordinates(s_touch, &x, &y, &strength, &count, 1);
    if (pressed && count > 0) {
        data->point.x = x;
        data->point.y = y;
        data->state = LV_INDEV_STATE_PRESSED;
    } else {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

static uint32_t tick_get_cb(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void lvgl_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t next = lv_timer_handler();
        if (next == LV_NO_TIMER_READY || next > 50) next = 50;
        vTaskDelay(pdMS_TO_TICKS(next < 5 ? 5 : next));
    }
}

/* ---------------- UI ---------------- */

static void toggle_cb(lv_event_t *e)
{
    (void)e;
    if (wardrive_running()) wardrive_stop();
    else                    wardrive_start();
}

/* Runs inside lv_timer_handler (same task as the UI), so no extra locking. */
static void ui_tick_cb(lv_timer_t *t)
{
    (void)t;
    wardrive_stats_t s = wardrive_get_stats();
    char b[72];

    snprintf(b, sizeof(b), "WiFi APs:  %lu", (unsigned long)s.wifi_unique);
    lv_label_set_text(s_lbl_wifi, b);
    snprintf(b, sizeof(b), "BLE devs:  %lu", (unsigned long)s.ble_unique);
    lv_label_set_text(s_lbl_ble, b);
    snprintf(b, sizeof(b), "Sweeps:    %lu  (seen %lu)",
             (unsigned long)s.wifi_sweeps, (unsigned long)s.observations);
    lv_label_set_text(s_lbl_sweep, b);
    snprintf(b, sizeof(b), "GPS:       %s", wardrive_has_fix() ? "FIX" : "no fix");
    lv_label_set_text(s_lbl_gps, b);
    snprintf(b, sizeof(b), "SD free:   %lu MB", (unsigned long)sdcard_free_mb());
    lv_label_set_text(s_lbl_sd, b);
    snprintf(b, sizeof(b), "Uptime:    %lu:%02lu:%02lu",
             (unsigned long)(s.elapsed_s / 3600),
             (unsigned long)((s.elapsed_s / 60) % 60),
             (unsigned long)(s.elapsed_s % 60));
    lv_label_set_text(s_lbl_time, b);
    lv_label_set_text(s_lbl_file, s.running ? s.file : (s.sd_error ? "SD ERROR" : "idle"));
    lv_label_set_text(s_btn_lbl, s.running ? "STOP" : "START");

    /* Live discovery feed. Only rebuild when something new was actually seen,
     * so a quiet screen costs nothing. */
    uint32_t seq = wardrive_seq();
    if (seq != s_feed_seq) {
        s_feed_seq = seq;

        wardrive_dev_t ds[8];
        size_t n = wardrive_recent(ds, sizeof(ds) / sizeof(ds[0]));
        char fb[320];
        size_t off = 0;
        for (size_t i = 0; i < n && off + 1 < sizeof(fb); ++i) {
            const wardrive_dev_t *d = &ds[i];
            const char *nm = d->name[0] ? d->name : (d->is_ble ? "(ble)" : "(hidden)");
            int w = snprintf(fb + off, sizeof(fb) - off, "%s%c%2u %4d %.12s",
                             i ? "\n" : "", d->is_ble ? 'B' : 'W',
                             (unsigned)d->channel, (int)d->rssi, nm);
            if (w < 0) break;
            off += (size_t)w;
            if (off >= sizeof(fb)) { off = sizeof(fb) - 1; break; }  /* truncated */
        }
        if (off == 0) snprintf(fb, sizeof(fb), "scanning...");
        lv_label_set_text(s_lbl_feed, fb);
    }

    /* Compact activity line: new finds over the last few sweeps. */
    uint8_t act[6];
    size_t an = wardrive_activity(act, sizeof(act) / sizeof(act[0]));
    char ab[48];
    size_t ao = snprintf(ab, sizeof(ab), "sweep +");
    for (size_t i = 0; i < an && ao < sizeof(ab); ++i) {
        ao += snprintf(ab + ao, sizeof(ab) - ao, "%u ", (unsigned)act[i]);
    }
    if (an == 0) snprintf(ab, sizeof(ab), "sweep +0");
    lv_label_set_text(s_lbl_act, ab);
}

static lv_obj_t *mk_label(lv_obj_t *parent, int y)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(0x00FF41), 0); /* Neon green text */
    lv_obj_align(l, LV_ALIGN_TOP_LEFT, 12, y);
    lv_label_set_text(l, "");
    return l;
}

static void build_ui(void)
{
    lv_obj_t *scr = lv_screen_active();
    
    /* Cyberpunk Dark Green Gradient Background */
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x051c05), 0);
    lv_obj_set_style_bg_grad_color(scr, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_grad_dir(scr, LV_GRAD_DIR_VER, 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    /* Decorative Top Border (Neon Cyan) */
    lv_obj_t *top_line = lv_obj_create(scr);
    lv_obj_remove_flag(top_line, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(top_line, 480, 4);
    lv_obj_align(top_line, LV_ALIGN_TOP_MID, 0, 0);
    lv_obj_set_style_bg_color(top_line, lv_color_hex(0x00ffff), 0);
    lv_obj_set_style_border_width(top_line, 0, 0);
    lv_obj_set_style_radius(top_line, 0, 0);

    /* Glitchy/Tech Title */
    lv_obj_t *title = lv_label_create(scr);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0xff00ff), 0); /* Neon Magenta */
    lv_label_set_text(title, "SYS.WARDRIVE_MONSTER");
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 20, 16);

    /* Data Panel (Cyberpunk terminal box) */
    lv_obj_t *panel = lv_obj_create(scr);
    lv_obj_remove_flag(panel, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(panel, 310, 250);
    lv_obj_align(panel, LV_ALIGN_TOP_LEFT, 16, 56);
    lv_obj_set_style_bg_color(panel, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(panel, LV_OPA_60, 0);
    lv_obj_set_style_border_color(panel, lv_color_hex(0x00ff41), 0);
    lv_obj_set_style_border_width(panel, 2, 0);
    lv_obj_set_style_radius(panel, 0, 0); /* Sharp corners */
    lv_obj_set_style_pad_all(panel, 0, 0);

    int y = 10, dy = 32;
    s_lbl_wifi  = mk_label(panel, y + 0 * dy);
    s_lbl_ble   = mk_label(panel, y + 1 * dy);
    s_lbl_sweep = mk_label(panel, y + 2 * dy);
    s_lbl_gps   = mk_label(panel, y + 3 * dy);
    s_lbl_sd    = mk_label(panel, y + 4 * dy);
    s_lbl_time  = mk_label(panel, y + 5 * dy);
    s_lbl_file  = mk_label(panel, y + 6 * dy);
    lv_obj_set_style_text_color(s_lbl_file, lv_color_hex(0x00ffff), 0);

    /* ---- LIVE column: scrolling list of the newest radios seen ---- */
    lv_obj_t *live = lv_obj_create(scr);
    lv_obj_remove_flag(live, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(live, 134, 220);
    lv_obj_align(live, LV_ALIGN_TOP_LEFT, 334, 56);
    lv_obj_set_style_bg_color(live, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(live, LV_OPA_60, 0);
    lv_obj_set_style_border_color(live, lv_color_hex(0x00ffff), 0);
    lv_obj_set_style_border_width(live, 2, 0);
    lv_obj_set_style_radius(live, 0, 0);
    lv_obj_set_style_pad_all(live, 6, 0);

    lv_obj_t *live_hdr = lv_label_create(live);
    lv_obj_set_style_text_font(live_hdr, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(live_hdr, lv_color_hex(0xff00ff), 0);
    lv_obj_align(live_hdr, LV_ALIGN_TOP_LEFT, 0, 0);
    lv_label_set_text(live_hdr, "LIVE FEED");

    s_lbl_feed = lv_label_create(live);
    lv_obj_set_style_text_font(s_lbl_feed, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_feed, lv_color_hex(0x00ff41), 0);
    lv_label_set_long_mode(s_lbl_feed, LV_LABEL_LONG_CLIP);
    lv_obj_set_width(s_lbl_feed, 122);
    lv_obj_align(s_lbl_feed, LV_ALIGN_TOP_LEFT, 0, 22);
    lv_label_set_text(s_lbl_feed, "scanning...");

    s_lbl_act = lv_label_create(scr);
    lv_obj_set_style_text_font(s_lbl_act, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_act, lv_color_hex(0x00ffff), 0);
    lv_obj_align(s_lbl_act, LV_ALIGN_TOP_LEFT, 334, 282);
    lv_label_set_text(s_lbl_act, "sweep +0");

    /* Cyberpunk Button */
    lv_obj_t *btn = lv_button_create(scr);
    lv_obj_set_size(btn, 120, 60);
    lv_obj_align(btn, LV_ALIGN_BOTTOM_RIGHT, -20, -20);
    lv_obj_set_style_bg_color(btn, lv_color_hex(0x000000), 0);
    lv_obj_set_style_border_color(btn, lv_color_hex(0xff00ff), 0);
    lv_obj_set_style_border_width(btn, 2, 0);
    lv_obj_set_style_radius(btn, 0, 0); /* Sharp */
    lv_obj_set_style_shadow_color(btn, lv_color_hex(0xff00ff), 0);
    lv_obj_set_style_shadow_width(btn, 15, 0);

    lv_obj_add_event_cb(btn, toggle_cb, LV_EVENT_CLICKED, NULL);
    s_btn_lbl = lv_label_create(btn);
    lv_obj_set_style_text_font(s_btn_lbl, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(s_btn_lbl, lv_color_hex(0xff00ff), 0);
    lv_obj_center(s_btn_lbl);
    lv_label_set_text(s_btn_lbl, "START");

    lv_timer_create(ui_tick_cb, 500, NULL);
}

/* ---------------- bring-up ---------------- */

esp_err_t display_start(void)
{
    /* Backlight on. */
    gpio_config_t bl = { .pin_bit_mask = 1ULL << LCD_PIN_BL, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&bl);
    gpio_set_level(LCD_PIN_BL, LCD_BL_ON_LEVEL);

    /* SPI bus. */
    spi_bus_config_t buscfg = {
        .sclk_io_num = LCD_PIN_SCK,
        .mosi_io_num = LCD_PIN_MOSI,
        .miso_io_num = LCD_PIN_MISO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_H_RES * LVGL_BUF_LINES * sizeof(uint16_t) + 64,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(LCD_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO),
                        TAG, "spi bus");

    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = LCD_PIN_DC,
        .cs_gpio_num = LCD_PIN_CS,
        .pclk_hz = LCD_SPI_CLOCK_HZ,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 10,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi(LCD_SPI_HOST, &io_cfg, &io),
                        TAG, "panel io");

    esp_lcd_panel_dev_config_t pcfg = {
        .reset_gpio_num = LCD_PIN_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st7796(io, &pcfg, &s_panel), TAG, "st7796");
    esp_lcd_panel_reset(s_panel);
    esp_lcd_panel_init(s_panel);
    esp_lcd_panel_invert_color(s_panel, true);
    esp_lcd_panel_swap_xy(s_panel, true);          /* portrait 320x480 -> landscape */
    /*
     * This panel's default scan direction already contains a reflection, so
     * swap_xy + a single mirror reads mirrored. Mirroring neither axis (or
     * both, for the 180-degree variant) gives right-reading text.
     */
    esp_lcd_panel_mirror(s_panel, false, false);
    esp_lcd_panel_disp_on_off(s_panel, true);

    /* Touch (FT6336U) on the shared board I2C bus. Non-fatal if absent. */
    i2c_master_bus_handle_t i2c = NULL;
    i2c_master_bus_config_t i2ccfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = BOARD_I2C_SDA,
        .scl_io_num = BOARD_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&i2ccfg, &i2c) == ESP_OK) {
        /* Report what is actually answering on the bus; the FT6336U should
         * show at 0x38 and the onboard ES8311 codec at 0x18. */
        char found[96] = ""; size_t fl = 0;
        for (uint8_t a = 0x08; a < 0x78; a++) {
            if (i2c_master_probe(i2c, a, 50) == ESP_OK && fl < sizeof(found) - 6) {
                fl += snprintf(found + fl, sizeof(found) - fl, "0x%02X ", a);
            }
        }
        ESP_LOGI(TAG, "I2C scan (SDA=%d SCL=%d): %s", BOARD_I2C_SDA, BOARD_I2C_SCL,
                 fl ? found : "nothing responded");

        esp_lcd_panel_io_handle_t tio = NULL;
        esp_lcd_panel_io_i2c_config_t tio_cfg = ESP_LCD_TOUCH_IO_I2C_FT5x06_CONFIG();
        if (esp_lcd_new_panel_io_i2c(i2c, &tio_cfg, &tio) == ESP_OK) {
            esp_lcd_touch_config_t tcfg = {
                .x_max = LCD_H_RES,
                .y_max = LCD_V_RES,
                .rst_gpio_num = TOUCH_PIN_RST,
                .int_gpio_num = TOUCH_PIN_INT,
                /* Must match the panel transform above, or taps land in the
                 * wrong place. */
                .flags = { .swap_xy = true, .mirror_x = false, .mirror_y = false },
            };
            if (esp_lcd_touch_new_i2c_ft5x06(tio, &tcfg, &s_touch) != ESP_OK) {
                ESP_LOGW(TAG, "touch init failed; screen stays read-only");
                s_touch = NULL;
            }
        }
    }

    /* LVGL core. */
    lv_init();
    lv_tick_set_cb(tick_get_cb);

    s_disp = lv_display_create(LCD_H_RES, LCD_V_RES);
    ESP_RETURN_ON_FALSE(s_disp, ESP_FAIL, TAG, "lv_display_create");

    size_t buf_bytes = LCD_H_RES * LVGL_BUF_LINES * sizeof(uint16_t);
    void *buf1 = heap_caps_malloc(buf_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    void *buf2 = heap_caps_malloc(buf_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    ESP_RETURN_ON_FALSE(buf1 && buf2, ESP_ERR_NO_MEM, TAG, "lvgl draw buffers");

    lv_display_set_buffers(s_disp, buf1, buf2, buf_bytes, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(s_disp, flush_cb);

    const esp_lcd_panel_io_callbacks_t cbs = { .on_color_trans_done = on_color_done };
    esp_lcd_panel_io_register_event_callbacks(io, &cbs, s_disp);

    if (s_touch) {
        lv_indev_t *indev = lv_indev_create();
        lv_indev_set_type(indev, LV_INDEV_TYPE_POINTER);
        lv_indev_set_display(indev, s_disp);
        lv_indev_set_read_cb(indev, touch_read_cb);
    }

    build_ui();
    xTaskCreatePinnedToCore(lvgl_task, "lvgl", 8192, NULL, 4, NULL, 1);

    ESP_LOGI(TAG, "display up (%dx%d), touch %s",
             LCD_H_RES, LCD_V_RES, s_touch ? "ok" : "absent");
    return ESP_OK;
}
