#include "display.h"

#include <stdio.h>

#include "board_config.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_st7796.h"
#include "esp_lcd_touch_ft5x06.h"
#include "esp_lvgl_port.h"
#include "esp_log.h"
#include "lvgl.h"
#include "sdcard.h"
#include "wardrive.h"

static const char *TAG = "display";

static lv_obj_t *s_lbl_wifi, *s_lbl_ble, *s_lbl_sweep, *s_lbl_gps,
                *s_lbl_sd, *s_lbl_time, *s_lbl_file, *s_btn_lbl;

/* ------- UI actions ------- */
static void toggle_cb(lv_event_t *e)
{
    (void)e;
    if (wardrive_running()) wardrive_stop();
    else                    wardrive_start();
}

/* Refresh the labels ~2x/sec from the logger's stats. Runs in the LVGL task,
 * so no extra locking is needed around the lv_label_set_text calls. */
static void tick_cb(lv_timer_t *t)
{
    (void)t;
    wardrive_stats_t s = wardrive_get_stats();
    char b[64];

    snprintf(b, sizeof(b), "WiFi APs:  %lu", (unsigned long)s.wifi_unique);
    lv_label_set_text(s_lbl_wifi, b);
    snprintf(b, sizeof(b), "BLE devs:  %lu", (unsigned long)s.ble_unique);
    lv_label_set_text(s_lbl_ble, b);
    snprintf(b, sizeof(b), "Sweeps:    %lu   (seen %lu)",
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
}

static lv_obj_t *mk_label(lv_obj_t *parent, int y)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_20, 0);
    lv_obj_align(l, LV_ALIGN_TOP_LEFT, 12, y);
    lv_label_set_text(l, "");
    return l;
}

static void build_ui(lv_disp_t *disp)
{
    lv_obj_t *scr = lv_disp_get_scr_act(disp);
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101418), 0);

    lv_obj_t *title = lv_label_create(scr);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0x33ff99), 0);
    lv_label_set_text(title, "WARDRIVE MONSTER");
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 6);

    int y = 52, dy = 32;
    s_lbl_wifi  = mk_label(scr, y + 0 * dy);
    s_lbl_ble   = mk_label(scr, y + 1 * dy);
    s_lbl_sweep = mk_label(scr, y + 2 * dy);
    s_lbl_gps   = mk_label(scr, y + 3 * dy);
    s_lbl_sd    = mk_label(scr, y + 4 * dy);
    s_lbl_time  = mk_label(scr, y + 5 * dy);
    s_lbl_file  = mk_label(scr, y + 6 * dy);
    lv_obj_set_style_text_color(s_lbl_file, lv_color_hex(0xaaaaaa), 0);

    lv_obj_t *btn = lv_btn_create(scr);
    lv_obj_set_size(btn, 150, 90);
    lv_obj_align(btn, LV_ALIGN_BOTTOM_RIGHT, -16, -16);
    lv_obj_add_event_cb(btn, toggle_cb, LV_EVENT_CLICKED, NULL);
    s_btn_lbl = lv_label_create(btn);
    lv_obj_set_style_text_font(s_btn_lbl, &lv_font_montserrat_28, 0);
    lv_obj_center(s_btn_lbl);
    lv_label_set_text(s_btn_lbl, "START");

    lv_timer_create(tick_cb, 500, NULL);
}

esp_err_t display_start(void)
{
    /* Backlight on. */
    gpio_config_t bl = { .pin_bit_mask = 1ULL << LCD_PIN_BL, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&bl);
    gpio_set_level(LCD_PIN_BL, LCD_BL_ON_LEVEL);

    /* SPI bus for the panel. */
    spi_bus_config_t buscfg = {
        .sclk_io_num = LCD_PIN_SCK,
        .mosi_io_num = LCD_PIN_MOSI,
        .miso_io_num = LCD_PIN_MISO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_H_RES * 80 * sizeof(uint16_t),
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

    esp_lcd_panel_handle_t panel = NULL;
    esp_lcd_panel_dev_config_t pcfg = {
        .reset_gpio_num = LCD_PIN_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st7796(io, &pcfg, &panel), TAG, "st7796");
    esp_lcd_panel_reset(panel);
    esp_lcd_panel_init(panel);
    esp_lcd_panel_invert_color(panel, true);
    esp_lcd_panel_swap_xy(panel, true);          /* landscape 480x320 */
    esp_lcd_panel_mirror(panel, true, false);
    esp_lcd_panel_disp_on_off(panel, true);

    /* Touch (FT6336U) shares the board I2C bus. */
    i2c_master_bus_handle_t i2c = NULL;
    i2c_master_bus_config_t i2ccfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = BOARD_I2C_SDA,
        .scl_io_num = BOARD_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .flags.enable_internal_pullup = true,
    };
    esp_lcd_touch_handle_t touch = NULL;
    if (i2c_new_master_bus(&i2ccfg, &i2c) == ESP_OK) {
        esp_lcd_panel_io_handle_t tio = NULL;
        esp_lcd_panel_io_i2c_config_t tio_cfg = ESP_LCD_TOUCH_IO_I2C_FT5x06_CONFIG();
        if (esp_lcd_new_panel_io_i2c(i2c, &tio_cfg, &tio) == ESP_OK) {
            esp_lcd_touch_config_t tcfg = {
                .x_max = LCD_H_RES,
                .y_max = LCD_V_RES,
                .rst_gpio_num = TOUCH_PIN_RST,
                .int_gpio_num = TOUCH_PIN_INT,
                .flags = { .swap_xy = true, .mirror_x = true, .mirror_y = false },
            };
            if (esp_lcd_touch_new_i2c_ft5x06(tio, &tcfg, &touch) != ESP_OK) {
                ESP_LOGW(TAG, "touch init failed; display stays read-only");
                touch = NULL;
            }
        }
    }

    /* LVGL port ties the panel + touch together and runs its own task. */
    const lvgl_port_cfg_t lv_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    ESP_RETURN_ON_ERROR(lvgl_port_init(&lv_cfg), TAG, "lvgl port");

    lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = io,
        .panel_handle = panel,
        .buffer_size = LCD_H_RES * 80,
        .double_buffer = true,
        .hres = LCD_H_RES,
        .vres = LCD_V_RES,
        .color_format = LV_COLOR_FORMAT_RGB565,
        .rotation = { .swap_xy = true, .mirror_x = true, .mirror_y = false },
        .flags = { .buff_spiram = true, .swap_bytes = true },
    };
    lv_disp_t *disp = lvgl_port_add_disp(&disp_cfg);
    if (touch) {
        lvgl_port_touch_cfg_t tp = { .disp = disp, .handle = touch };
        lvgl_port_add_touch(&tp);
    }

    if (lvgl_port_lock(0)) {
        build_ui(disp);
        lvgl_port_unlock();
    }
    ESP_LOGI(TAG, "display up (%dx%d)", LCD_H_RES, LCD_V_RES);
    return ESP_OK;
}
