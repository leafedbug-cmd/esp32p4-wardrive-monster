#include "display.h"
#include "eth_tools.h"
#include "usb_tools.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "alpr_db.h"
#include "board_config.h"
#include "c5_link.h"
#include "c6_sdio.h"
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
#include "gps.h"
#include "lvgl.h"
#include "node_fleet.h"
#include "nrf_link.h"
#include "oui.h"
#include "rf_intel.h"
#include "sdcard.h"
#include "wardrive.h"

static const char *TAG = "display";

/*
 * LVGL is driven directly here rather than through esp_lvgl_port: that
 * component still compiles its MIPI-DSI path against a callback field that
 * IDF 6.1 renamed, and this build is SPI-only, so the port layer would add a
 * version coupling for nothing. Everything below is plain LVGL 9 + esp_lcd.
 */

/* ---- Tactical cyberpunk dark palette ----------------------------------- */
#define C_BG        0x04070c
#define C_HDR       0x060b12
#define C_DOCK      0x070d16
#define C_PANEL     0x0b121b
#define C_CARD      0x0e1722
#define C_BORDER    0x18283a
#define C_CYAN      0x00e5ff
#define C_SKY       0x38bdf8
#define C_VIOLET    0xb46cff
#define C_MAGENTA   0xff2bd6
#define C_GREEN     0x39ff14
#define C_AMBER     0xffb000
#define C_RED       0xff2a4d
#define C_INK       0xe2f5ff
#define C_SUB       0x7c97ad
#define C_DIM       0x40576b

#define C_TEAL      0x00d4aa
#define TAB_COUNT   7
#define HDR_H       30
#define DOCK_H      42
#define PAGE_H      (LCD_V_RES - HDR_H - DOCK_H)
#define CARD_POOL   WARDRIVE_TAB_FEED_MAX
#define LVGL_BUF_LINES 32

static const uint32_t s_tab_colors[TAB_COUNT] = {
    C_CYAN, C_VIOLET, C_SKY, C_MAGENTA, C_AMBER, C_GREEN, C_TEAL
};

static esp_lcd_panel_handle_t  s_panel;
static esp_lcd_touch_handle_t  s_touch;
static lv_display_t           *s_disp;

/* PSRAM 320x480 RGB565 shadow framebuffer for instant .BMP screenshots */
static uint16_t *s_fb_shadow;
static uint32_t  s_snap_seq;
static volatile int s_req_tab = -1;
static lv_obj_t *s_toast_box, *s_toast_lbl;
static int64_t   s_toast_until_us;

/* Navigation shell */
static lv_obj_t *s_pages[TAB_COUNT];
static lv_obj_t *s_dock_btns[TAB_COUNT];
static lv_obj_t *s_dock_ind[TAB_COUNT];
static lv_obj_t *s_dock_ico[TAB_COUNT];
static lv_obj_t *s_dock_txt[TAB_COUNT];
static int       s_active_tab;

/* Top telemetry bar */
static lv_obj_t *s_hdr_rec_dot;
static lv_obj_t *s_hdr_clock;
static lv_obj_t *s_pill_c6, *s_pill_c5, *s_pill_nrf, *s_pill_n1, *s_pill_n2, *s_pill_n3, *s_pill_n4, *s_pill_n5, *s_pill_gps, *s_pill_sd;

/* Direct RGB565 pixel canvases */
typedef struct {
    lv_obj_t *canvas;
    uint16_t *px;
    int       w;
    int       h;
    uint32_t  stride_bytes;
} gfx_buf_t;

static gfx_buf_t s_wf_spec_gfx;
static gfx_buf_t s_wf_gfx;
static gfx_buf_t s_wifi_spec_gfx;
static gfx_buf_t s_ble_prox_gfx;
static gfx_buf_t s_zig_spec_gfx;
static gfx_buf_t s_sec_bar_gfx;
static gfx_buf_t s_hunt_geiger_gfx;
static gfx_buf_t s_hunt_scope_gfx;
static gfx_buf_t s_gps_snr_gfx;

/* Edge alert light bar: four strips on the top layer. */
#define LIGHTBAR_W              10
#define LIGHTBAR_STEP_MS        110
#define LIGHTBAR_POLICE_DUR_US  8000000LL
#define LIGHTBAR_ALPR_DUR_US    5000000LL
#define C_LB_RED                0xff1a1a
#define C_LB_BLUE               0x1a4dff
#define C_LB_WHITE              0xffffff
enum { LB_TOP, LB_BOTTOM, LB_LEFT, LB_RIGHT, LB_COUNT };
typedef enum { LB_MODE_OFF = 0, LB_MODE_ALPR = 1, LB_MODE_POLICE = 2, LB_MODE_RAVEN = 3 } lb_mode_t;
static lv_obj_t  *s_lightbar[LB_COUNT];
static int64_t    s_lightbar_until_us;
static uint32_t   s_lightbar_step;
static lb_mode_t  s_lightbar_mode;
static uint32_t   s_last_axon_cnt;
static uint32_t   s_last_fleet_cnt;
static uint32_t   s_last_flock_cnt;
static uint32_t   s_last_raven_cnt;
static bool    s_rec_blink;

/* OPS tab widgets */
static lv_obj_t *s_stat_val[4];
static lv_obj_t *s_stat_bar[4];
static lv_obj_t *s_stat_sub_wifi;
static lv_obj_t *s_stat_sub_nodes;
static lv_obj_t *s_act_meta;
static lv_obj_t *s_hot_empty;
typedef struct {
    lv_obj_t *row;
    lv_obj_t *stripe;
    lv_obj_t *badge;
    lv_obj_t *title;
    lv_obj_t *meta;
    uint8_t   addr[6];
    uint8_t   kind;
    bool      valid;
} hot_row_t;
static hot_row_t s_hot_rows[3];

/* NET tab widgets (Ethernet 100M + USB 2.0 OTG Host) */
static lv_obj_t *s_eth_pill;
static lv_obj_t *s_eth_http_lbl;
static lv_obj_t *s_eth_info;
static lv_obj_t *s_eth_hosts;
static lv_obj_t *s_usb_pill;
static lv_obj_t *s_usb_info;
static lv_obj_t *s_usb_warn;
static lv_obj_t *s_c6_title, *s_c6_sub, *s_c5_sub, *s_nrf_sub;
static lv_obj_t *s_gps_card, *s_gps_stripe, *s_gps_title, *s_gps_sub, *s_gps_bar;
static lv_obj_t *s_surv_card, *s_surv_stripe, *s_surv_head, *s_surv_pill, *s_surv_body;
static lv_obj_t *s_surv_box[4], *s_surv_lbl[4], *s_surv_cnt[4];
static lv_obj_t *s_rec_btn, *s_rec_btn_lbl, *s_sess_lbl;
static uint32_t  s_seen_surv_seq;
static uint32_t  s_last_gps_poi_idx = UINT32_MAX;
static rf_surv_hit_t s_last_surv_hit;

/* FALL tab widgets */
static lv_obj_t *s_wf_advisor;

/* List tabs & sort/filter toggles */
typedef struct {
    lv_obj_t *card;
    lv_obj_t *stripe;
    lv_obj_t *title;
    lv_obj_t *meta;
    lv_obj_t *badge;
    lv_obj_t *rssi_txt;
    lv_obj_t *bars[5];
    uint8_t   addr[6];
    uint8_t   kind;
    bool      valid;
} dev_card_t;

static lv_obj_t  *s_wifi_hdr, *s_wifi_sort_lbl, *s_wifi_empty;
static dev_card_t s_wifi_cards[CARD_POOL];
static bool       s_wifi_sort_rssi = true;

static lv_obj_t  *s_ble_hdr, *s_ble_sort_lbl, *s_ble_empty;
static dev_card_t s_ble_cards[CARD_POOL];
static bool       s_ble_sort_rssi   = true;

static lv_obj_t  *s_hub_badge, *s_node_state_lbl[5], *s_node_stats_lbl[5], *s_node_empty;
static dev_card_t s_node_cards[CARD_POOL];

/* SEC tab widgets */
static lv_obj_t  *s_sec_threat_pill, *s_sec_legend, *s_sec_empty;
static lv_obj_t  *s_ven_name[5], *s_ven_cnt[5], *s_ven_bar[5];
static dev_card_t s_sec_cards[CARD_POOL];

/* Fox-Hunt Target Lock Modal */
static lv_obj_t *s_hunt_modal;
static lv_obj_t *s_hunt_title, *s_hunt_meta, *s_hunt_rssi, *s_hunt_trend, *s_hunt_stats;
static bool      s_hunt_open;
static uint8_t   s_hunt_addr[6];
static uint8_t   s_hunt_kind;

/* GPS & Antenna Tuner Modal */
static lv_obj_t *s_gps_modal;
static lv_obj_t *s_gps_m_pill, *s_gps_m_state, *s_gps_m_pos, *s_gps_m_uart, *s_gps_m_bars_lbl, *s_gps_m_nmea;
static bool      s_gps_open;

static uint32_t s_tick_num;

static void ui_tick_cb(lv_timer_t *t);

/* ---------------- LVGL plumbing ---------------- */

static bool on_color_done(esp_lcd_panel_io_handle_t io,
                          esp_lcd_panel_io_event_data_t *edata, void *ctx)
{
    (void)io; (void)edata;
    lv_display_flush_ready((lv_display_t *)ctx);
    return false;
}

static void flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    /* Snapshot native RGB565 pixels before byte-swapping for SPI transport. */
    if (s_fb_shadow) {
        int32_t x1 = area->x1 < 0 ? 0 : area->x1;
        int32_t y1 = area->y1 < 0 ? 0 : area->y1;
        int32_t x2 = area->x2 >= LCD_H_RES ? LCD_H_RES - 1 : area->x2;
        int32_t y2 = area->y2 >= LCD_V_RES ? LCD_V_RES - 1 : area->y2;
        int32_t span = (area->x2 - area->x1 + 1);
        const uint16_t *src = (const uint16_t *)px_map;
        if (x2 >= x1 && y2 >= y1) {
            int32_t cpy = x2 - x1 + 1;
            for (int32_t y = y1; y <= y2; y++) {
                memcpy(&s_fb_shadow[y * LCD_H_RES + x1],
                       &src[(y - area->y1) * span + (x1 - area->x1)],
                       (size_t)cpy * sizeof(uint16_t));
            }
        }
    }

    /* LVGL renders RGB565 little-endian; the ST7796 wants big-endian. */
    lv_draw_sw_rgb565_swap(px_map, lv_area_get_size(area));
    esp_lcd_panel_draw_bitmap(s_panel, area->x1, area->y1,
                              area->x2 + 1, area->y2 + 1, px_map);
    (void)disp;
}

static void touch_read_cb(lv_indev_t *indev, lv_indev_data_t *data)
{
    (void)indev;
    esp_lcd_touch_point_data_t pt = {0};
    uint8_t count = 0;

    if (!s_touch) { data->state = LV_INDEV_STATE_RELEASED; return; }

    if (esp_lcd_touch_read_data(s_touch) == ESP_OK &&
        esp_lcd_touch_get_data(s_touch, &pt, &count, 1) == ESP_OK &&
        count > 0) {
        data->point.x = pt.x;
        data->point.y = pt.y;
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
        /* Keep the loop brisk so the input timer polls the panel often. */
        if (next == LV_NO_TIMER_READY || next > 8) next = 8;
        vTaskDelay(pdMS_TO_TICKS(next < 2 ? 2 : next));
    }
}

/* ---------------- direct RGB565 pixel graphics engine ---------------- */

static inline uint16_t rgb565_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t)(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

static inline uint16_t rgb565_hex(uint32_t hex)
{
    return rgb565_rgb((uint8_t)((hex >> 16) & 0xFF),
                      (uint8_t)((hex >> 8) & 0xFF),
                      (uint8_t)(hex & 0xFF));
}

static inline uint16_t blend565(uint16_t bg, uint16_t fg, uint8_t alpha)
{
    if (alpha == 0) return bg;
    if (alpha == 255) return fg;
    uint32_t a = alpha;
    uint32_t inv = 255 - a;
    uint32_t br = (bg >> 11) & 0x1F, bgc = (bg >> 5) & 0x3F, bb = bg & 0x1F;
    uint32_t fr = (fg >> 11) & 0x1F, fgc = (fg >> 5) & 0x3F, fb = fg & 0x1F;
    uint32_t r = (br * inv + fr * a + 127) / 255;
    uint32_t g = (bgc * inv + fgc * a + 127) / 255;
    uint32_t b = (bb * inv + fb * a + 127) / 255;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

static inline uint16_t *gfx_row(const gfx_buf_t *g, int y)
{
    return (uint16_t *)((uint8_t *)g->px + (size_t)y * g->stride_bytes);
}

static void gfx_clear(const gfx_buf_t *g, uint16_t c)
{
    if (!g->px) return;
    for (int y = 0; y < g->h; y++) {
        uint16_t *row = gfx_row(g, y);
        for (int x = 0; x < g->w; x++) row[x] = c;
    }
}

static inline void gfx_px(const gfx_buf_t *g, int x, int y, uint16_t c)
{
    if (!g->px || (unsigned)x >= (unsigned)g->w || (unsigned)y >= (unsigned)g->h) return;
    gfx_row(g, y)[x] = c;
}

static inline void gfx_px_blend(const gfx_buf_t *g, int x, int y, uint16_t c, uint8_t a)
{
    if (!g->px || (unsigned)x >= (unsigned)g->w || (unsigned)y >= (unsigned)g->h) return;
    uint16_t *p = &gfx_row(g, y)[x];
    *p = blend565(*p, c, a);
}

static void gfx_hline(const gfx_buf_t *g, int x0, int x1, int y, uint16_t c, uint8_t a)
{
    if (!g->px || (unsigned)y >= (unsigned)g->h) return;
    if (x0 > x1) { int t = x0; x0 = x1; x1 = t; }
    if (x1 < 0 || x0 >= g->w) return;
    if (x0 < 0) x0 = 0;
    if (x1 >= g->w) x1 = g->w - 1;
    uint16_t *row = gfx_row(g, y);
    if (a == 255) {
        for (int x = x0; x <= x1; x++) row[x] = c;
    } else {
        for (int x = x0; x <= x1; x++) row[x] = blend565(row[x], c, a);
    }
}

static void gfx_vline(const gfx_buf_t *g, int x, int y0, int y1, uint16_t c, uint8_t a)
{
    if (!g->px || (unsigned)x >= (unsigned)g->w) return;
    if (y0 > y1) { int t = y0; y0 = y1; y1 = t; }
    if (y1 < 0 || y0 >= g->h) return;
    if (y0 < 0) y0 = 0;
    if (y1 >= g->h) y1 = g->h - 1;
    for (int y = y0; y <= y1; y++) {
        uint16_t *p = &gfx_row(g, y)[x];
        *p = (a == 255) ? c : blend565(*p, c, a);
    }
}

static void gfx_rect_fill(const gfx_buf_t *g, int x, int y, int w, int h, uint16_t c, uint8_t a)
{
    for (int yy = y; yy < y + h; yy++) {
        gfx_hline(g, x, x + w - 1, yy, c, a);
    }
}

static void gfx_line(const gfx_buf_t *g, int x0, int y0, int x1, int y1, uint16_t c, uint8_t a)
{
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        gfx_px_blend(g, x0, y0, c, a);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static void gfx_disc(const gfx_buf_t *g, int cx, int cy, int r, uint16_t c, uint8_t a)
{
    int r2 = r * r;
    for (int dy = -r; dy <= r; dy++) {
        int yy = cy + dy;
        if ((unsigned)yy >= (unsigned)g->h) continue;
        for (int dx = -r; dx <= r; dx++) {
            if (dx * dx + dy * dy <= r2) gfx_px_blend(g, cx + dx, yy, c, a);
        }
    }
}

static bool gfx_create(gfx_buf_t *g, lv_obj_t *parent, int w, int h)
{
    uint32_t stride = lv_draw_buf_width_to_stride(w, LV_COLOR_FORMAT_RGB565);
    size_t bytes = (size_t)stride * (size_t)h;
    void *px = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!px) px = heap_caps_malloc(bytes, MALLOC_CAP_8BIT);
    if (!px) return false;
    memset(px, 0, bytes);

    g->canvas = lv_canvas_create(parent);
    g->px = (uint16_t *)px;
    g->w = w;
    g->h = h;
    g->stride_bytes = stride;
    lv_canvas_set_buffer(g->canvas, px, w, h, LV_COLOR_FORMAT_RGB565);
    lv_obj_remove_flag(g->canvas, LV_OBJ_FLAG_SCROLLABLE);
    return true;
}

static uint16_t thermal_color(int dbm)
{
    /* Map -100..-28 dBm -> 0..255 thermal plasma color */
    int v = (dbm + 100) * 255 / 72;
    if (v <= 0) return rgb565_hex(0x04070c);
    if (v > 255) v = 255;

    uint8_t r, g, b;
    if (v < 64) {
        int t = v * 4;
        r = 4;
        g = (uint8_t)(10 + (t * 45) / 255);
        b = (uint8_t)(28 + (t * 165) / 255);
    } else if (v < 128) {
        int t = (v - 64) * 4;
        r = 0;
        g = (uint8_t)(55 + (t * 175) / 255);
        b = (uint8_t)(193 + (t * 62) / 255);
    } else if (v < 192) {
        int t = (v - 128) * 4;
        r = (uint8_t)((t * 245) / 255);
        g = (uint8_t)(230 + (t * 25) / 255);
        b = (uint8_t)(255 - (t * 230) / 255);
    } else {
        int t = (v - 192) * 4;
        r = 255;
        g = (uint8_t)(195 - (t * 65) / 255 + (t * 125) / 255);
        if (t > 160) g = 255;
        b = (uint8_t)((t * 235) / 255);
    }
    return rgb565_rgb(r, g, b);
}

/* ---------------- toast & SD BMP screenshot ---------------- */

static void show_toast_dur(const char *msg, uint32_t col, int64_t dur_us)
{
    if (!s_toast_box || !s_toast_lbl) return;
    lv_label_set_text(s_toast_lbl, msg);
    lv_obj_set_style_text_color(s_toast_lbl, lv_color_hex(col), 0);
    lv_obj_set_style_border_color(s_toast_box, lv_color_hex(col), 0);
    lv_obj_remove_flag(s_toast_box, LV_OBJ_FLAG_HIDDEN);
    s_toast_until_us = esp_timer_get_time() + dur_us;
}

static void show_toast(const char *msg, uint32_t col)
{
    show_toast_dur(msg, col, 2400000LL);
}

static esp_err_t write_shadow_bmp(const char *path)
{
    if (!s_fb_shadow || !sdcard_mounted() || !path || !path[0]) {
        return ESP_ERR_INVALID_STATE;
    }

    FILE *f = fopen(path, "wb");
    if (!f) return ESP_FAIL;

    uint32_t img_sz = (uint32_t)LCD_H_RES * (uint32_t)LCD_V_RES * 3U;
    uint32_t file_sz = 54U + img_sz;
    uint8_t hdr[54] = {
        'B', 'M',
        (uint8_t)(file_sz & 0xFF), (uint8_t)((file_sz >> 8) & 0xFF),
        (uint8_t)((file_sz >> 16) & 0xFF), (uint8_t)((file_sz >> 24) & 0xFF),
        0, 0, 0, 0,
        54, 0, 0, 0,
        40, 0, 0, 0,
        (uint8_t)(LCD_H_RES & 0xFF), (uint8_t)((LCD_H_RES >> 8) & 0xFF), 0, 0,
        (uint8_t)(LCD_V_RES & 0xFF), (uint8_t)((LCD_V_RES >> 8) & 0xFF), 0, 0,
        1, 0,
        24, 0,
        0, 0, 0, 0,
        (uint8_t)(img_sz & 0xFF), (uint8_t)((img_sz >> 8) & 0xFF),
        (uint8_t)((img_sz >> 16) & 0xFF), (uint8_t)((img_sz >> 24) & 0xFF),
        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    };
    fwrite(hdr, 1, sizeof(hdr), f);

    uint8_t row[LCD_H_RES * 3];
    for (int y = LCD_V_RES - 1; y >= 0; y--) {
        const uint16_t *src = &s_fb_shadow[y * LCD_H_RES];
        for (int x = 0; x < LCD_H_RES; x++) {
            uint16_t c = src[x];
            uint8_t r5 = (uint8_t)((c >> 11) & 0x1F);
            uint8_t g6 = (uint8_t)((c >> 5) & 0x3F);
            uint8_t b5 = (uint8_t)(c & 0x1F);
            row[x * 3 + 0] = (uint8_t)((b5 << 3) | (b5 >> 2));
            row[x * 3 + 1] = (uint8_t)((g6 << 2) | (g6 >> 4));
            row[x * 3 + 2] = (uint8_t)((r5 << 3) | (r5 >> 2));
        }
        fwrite(row, 1, sizeof(row), f);
    }
    fflush(f);
    fsync(fileno(f));
    fclose(f);
    return ESP_OK;
}

esp_err_t display_save_screenshot(const char *path)
{
    return write_shadow_bmp(path);
}

void display_request_tab(int idx)
{
    if (idx >= 0 && idx < TAB_COUNT) {
        s_req_tab = idx;
    }
}

static void save_screenshot_bmp(void)
{
    if (!s_fb_shadow || !sdcard_mounted()) {
        show_toast("SD NOT MOUNTED", C_RED);
        return;
    }

    char fname[36];
    snprintf(fname, sizeof(fname), "snap-%04lu.bmp", (unsigned long)(++s_snap_seq));
    char path[64];
    snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, fname);

    if (write_shadow_bmp(path) != ESP_OK) {
        show_toast("BMP OPEN FAILED", C_RED);
        return;
    }

    char msg[48];
    snprintf(msg, sizeof(msg), "SAVED %s", fname);
    show_toast(msg, C_GREEN);
    ESP_LOGI(TAG, "saved screenshot %s", path);
}

/* ---------------- custom tactical frame rendering ---------------- */

static void step_waterfall_and_trace(const rf_bands_t *bd, bool redraw_trace)
{
    gfx_buf_t *wf = &s_wf_gfx;
    if (wf->px) {
        for (int y = wf->h - 1; y > 0; y--) {
            memcpy(gfx_row(wf, y), gfx_row(wf, y - 1), wf->stride_bytes);
        }

        int w = wf->w;
        int x_split1 = (w * 14) / 46;
        int x_split2 = (w * 30) / 46;
        uint16_t *top = gfx_row(wf, 0);

        for (int x = 0; x < w; x++) {
            if (x == x_split1 || x == x_split2) {
                top[x] = rgb565_hex(C_BORDER);
                continue;
            }
            int dbm = -100;
            if (x < x_split1) {
                int b = (x * 14) / (x_split1 > 0 ? x_split1 : 1);
                if (b > 13) b = 13;
                dbm = bd->live_w24[b];
            } else if (x < x_split2) {
                int span = x_split2 - x_split1;
                int b = ((x - x_split1) * 16) / (span > 0 ? span : 1);
                if (b > 15) b = 15;
                dbm = bd->live_w5[b];
            } else {
                int span = w - x_split2;
                int b = ((x - x_split2) * 16) / (span > 0 ? span : 1);
                if (b > 15) b = 15;
                dbm = bd->live_zig[b];
            }
            top[x] = thermal_color(dbm);
        }

        if (s_active_tab == 1) lv_obj_invalidate(wf->canvas);
    }

    if (redraw_trace && s_wf_spec_gfx.px) {
        gfx_buf_t *sp = &s_wf_spec_gfx;
        gfx_clear(sp, rgb565_hex(C_PANEL));
        int w = sp->w, h = sp->h;
        int x_split1 = (w * 14) / 46;
        int x_split2 = (w * 30) / 46;
        gfx_vline(sp, x_split1, 0, h - 1, rgb565_hex(C_BORDER), 255);
        gfx_vline(sp, x_split2, 0, h - 1, rgb565_hex(C_BORDER), 255);
        gfx_hline(sp, 0, w - 1, h - 1, rgb565_hex(C_BORDER), 255);

        for (int x = 0; x < w; x++) {
            if (x == x_split1 || x == x_split2) continue;
            int live = -100, peak = -100;
            uint16_t col = rgb565_hex(C_CYAN);
            if (x < x_split1) {
                int b = (x * 14) / (x_split1 > 0 ? x_split1 : 1);
                if (b > 13) b = 13;
                live = bd->live_w24[b];
                peak = bd->peak_w24[b];
                col = rgb565_hex(C_CYAN);
            } else if (x < x_split2) {
                int b = ((x - x_split1) * 16) / (x_split2 - x_split1);
                if (b > 15) b = 15;
                live = bd->live_w5[b];
                peak = bd->peak_w5[b];
                col = rgb565_hex(C_SKY);
            } else {
                int b = ((x - x_split2) * 16) / (w - x_split2);
                if (b > 15) b = 15;
                live = bd->live_zig[b];
                peak = bd->peak_zig[b];
                col = rgb565_hex(C_AMBER);
            }
            if (live > -98) {
                int lh = ((live + 100) * (h - 4)) / 72;
                if (lh > h - 3) lh = h - 3;
                if (lh > 0) gfx_vline(sp, x, (h - 1) - lh, h - 2, col, 175);
            }
            if (peak > -98) {
                int ph = ((peak + 100) * (h - 4)) / 72;
                if (ph > h - 3) ph = h - 3;
                gfx_px(sp, x, (h - 2) - ph, rgb565_hex(0xffffff));
            }
        }
        lv_obj_invalidate(sp->canvas);
    }
}

static void draw_wifi_spectrum(const rf_bands_t *bd)
{
    gfx_buf_t *g = &s_wifi_spec_gfx;
    if (!g->px) return;

    const uint16_t c_bg   = rgb565_hex(C_PANEL);
    const uint16_t c_grid = rgb565_hex(0x132232);
    const uint16_t c_24   = rgb565_hex(C_CYAN);
    const uint16_t c_5g   = rgb565_hex(C_SKY);
    const uint16_t c_peak = rgb565_hex(0xffffff);

    gfx_clear(g, c_bg);
    int w = g->w, h = g->h;
    int split_x = w / 2;

    for (int gy = 1; gy <= 3; gy++) {
        int y = (h * gy) / 4;
        for (int x = 0; x < w; x += 4) gfx_px(g, x, y, c_grid);
    }
    gfx_vline(g, split_x, 2, h - 2, rgb565_hex(C_BORDER), 255);
    gfx_hline(g, 0, w - 1, h - 1, rgb565_hex(C_BORDER), 255);

    int h24[150] = {0}, p24[150] = {0};
    int h5g[150] = {0}, p5g[150] = {0};
    int left_w = split_x - 4;
    int right_w = (w - split_x) - 4;
    if (left_w > 150) left_w = 150;
    if (right_w > 150) right_w = 150;

    for (int ch = 0; ch < 14; ch++) {
        if (bd->peak_w24[ch] <= -98) continue;
        int live = bd->live_w24[ch] > -28 ? -28 : bd->live_w24[ch];
        int peak = bd->peak_w24[ch] > -28 ? -28 : bd->peak_w24[ch];
        int amp_l = live > -98 ? ((live + 100) * (h - 10)) / 72 + (int)bd->cnt_w24[ch] * 2 : 0;
        int amp_p = ((peak + 100) * (h - 10)) / 72 + (int)bd->cnt_w24[ch] * 2;
        if (amp_l > h - 6) amp_l = h - 6;
        if (amp_p > h - 6) amp_p = h - 6;
        int cx = 8 + (ch * (left_w - 16)) / 13;
        int bw = 11;
        for (int dx = -bw; dx <= bw; dx++) {
            int px = cx + dx;
            if (px < 0 || px >= left_w) continue;
            int sh_l = (amp_l * (bw * bw - dx * dx)) / (bw * bw);
            int sh_p = (amp_p * (bw * bw - dx * dx)) / (bw * bw);
            if (sh_l > h24[px]) h24[px] = sh_l;
            if (sh_p > p24[px]) p24[px] = sh_p;
        }
    }

    for (int b = 0; b < 16; b++) {
        if (bd->peak_w5[b] <= -98) continue;
        int live = bd->live_w5[b] > -28 ? -28 : bd->live_w5[b];
        int peak = bd->peak_w5[b] > -28 ? -28 : bd->peak_w5[b];
        int amp_l = live > -98 ? ((live + 100) * (h - 10)) / 72 + (int)bd->cnt_w5[b] * 2 : 0;
        int amp_p = ((peak + 100) * (h - 10)) / 72 + (int)bd->cnt_w5[b] * 2;
        if (amp_l > h - 6) amp_l = h - 6;
        if (amp_p > h - 6) amp_p = h - 6;
        int cx = 7 + (b * (right_w - 14)) / 15;
        int bw = 8;
        for (int dx = -bw; dx <= bw; dx++) {
            int px = cx + dx;
            if (px < 0 || px >= right_w) continue;
            int sh_l = (amp_l * (bw * bw - dx * dx)) / (bw * bw);
            int sh_p = (amp_p * (bw * bw - dx * dx)) / (bw * bw);
            if (sh_l > h5g[px]) h5g[px] = sh_l;
            if (sh_p > p5g[px]) p5g[px] = sh_p;
        }
    }

    for (int x = 0; x < left_w; x++) {
        if (h24[x] > 0) {
            int top = (h - 2) - h24[x];
            for (int y = top; y < h - 1; y++) {
                uint8_t a = (uint8_t)(210 - ((y - top) * 145) / (h24[x] + 1));
                gfx_px_blend(g, 2 + x, y, c_24, a);
            }
        }
        if (p24[x] > 0) gfx_px(g, 2 + x, (h - 2) - p24[x], c_peak);
    }

    for (int x = 0; x < right_w; x++) {
        if (h5g[x] > 0) {
            int top = (h - 2) - h5g[x];
            for (int y = top; y < h - 1; y++) {
                uint8_t a = (uint8_t)(210 - ((y - top) * 145) / (h5g[x] + 1));
                gfx_px_blend(g, split_x + 2 + x, y, c_5g, a);
            }
        }
        if (p5g[x] > 0) gfx_px(g, split_x + 2 + x, (h - 2) - p5g[x], c_peak);
    }

    lv_obj_invalidate(g->canvas);
}

static void draw_ble_proximity(const wardrive_spectrum_t *sp)
{
    gfx_buf_t *g = &s_ble_prox_gfx;
    if (!g->px) return;

    const uint16_t c_bg    = rgb565_hex(C_PANEL);
    const uint16_t c_track = rgb565_hex(0x131d2a);
    const uint16_t cols[3] = {
        rgb565_hex(C_GREEN), rgb565_hex(C_MAGENTA), rgb565_hex(C_SKY)
    };
    uint16_t vals[3] = { sp->ble_near, sp->ble_mid, sp->ble_far };
    uint16_t total = vals[0] + vals[1] + vals[2];
    if (total == 0) total = 1;

    gfx_clear(g, c_bg);
    int bar_x = 58;
    int bar_w = g->w - bar_x - 6;

    for (int i = 0; i < 3; i++) {
        int y = 3 + i * 16;
        gfx_rect_fill(g, bar_x, y, bar_w, 10, c_track, 255);
        int fill = (int)((uint32_t)vals[i] * (uint32_t)bar_w / (uint32_t)total);
        if (vals[i] > 0 && fill < 6) fill = 6;
        for (int x = 0; x < fill; x++) {
            uint8_t a = (uint8_t)(130 + (x * 125) / (fill > 1 ? fill : 1));
            gfx_vline(g, bar_x + x, y, y + 9, cols[i], a);
        }
        if (fill > 2) {
            gfx_vline(g, bar_x + fill - 1, y, y + 9, rgb565_hex(0xffffff), 210);
        }
    }

    lv_obj_invalidate(g->canvas);
}

static void draw_zig_spectrum(const rf_bands_t *bd)
{
    gfx_buf_t *g = &s_zig_spec_gfx;
    if (!g->px) return;

    const uint16_t c_bg    = rgb565_hex(C_PANEL);
    const uint16_t c_grid  = rgb565_hex(0x1b242c);
    const uint16_t c_track = rgb565_hex(0x141b22);
    const uint16_t c_amb   = rgb565_hex(C_AMBER);
    const uint16_t c_red   = rgb565_hex(0xff5e00);
    const uint16_t c_cap   = rgb565_hex(0xfff0b3);

    gfx_clear(g, c_bg);
    int w = g->w, h = g->h;

    for (int gy = 1; gy <= 3; gy++) {
        int y = (h * gy) / 4;
        for (int x = 0; x < w; x += 4) gfx_px(g, x, y, c_grid);
    }

    int slot = w / 16;
    int bar_w = slot - 4;
    if (bar_w < 6) bar_w = 6;
    int left_pad = (w - slot * 16) / 2 + 2;

    for (int i = 0; i < 16; i++) {
        int bx = left_pad + i * slot;
        gfx_rect_fill(g, bx, 3, bar_w, h - 5, c_track, 255);

        if (bd->peak_zig[i] <= -98) continue;
        int peak = bd->peak_zig[i] > -28 ? -28 : bd->peak_zig[i];
        int live = bd->live_zig[i] > -28 ? -28 : bd->live_zig[i];
        int p_h = ((peak + 100) * (h - 8)) / 72 + (int)bd->cnt_zig[i] * 3;
        int l_h = live > -98 ? ((live + 100) * (h - 8)) / 72 + (int)bd->cnt_zig[i] * 3 : 4;
        if (p_h > h - 6) p_h = h - 6;
        if (l_h > p_h)   l_h = p_h;

        int top = (h - 2) - l_h;
        for (int y = top; y < h - 2; y++) {
            uint16_t col = (y < top + l_h / 2) ? c_amb : c_red;
            gfx_hline(g, bx, bx + bar_w - 1, y, col, 220);
        }
        gfx_hline(g, bx, bx + bar_w - 1, (h - 2) - p_h, c_cap, 255);
    }

    lv_obj_invalidate(g->canvas);
}

static void draw_sec_bar(const rf_summary_t *sum)
{
    gfx_buf_t *g = &s_sec_bar_gfx;
    if (!g->px) return;

    uint32_t seg_vals[5] = {
        sum->wpa3_cnt, sum->wpa2_cnt, sum->wpa_cnt, sum->wep_cnt, sum->open_cnt
    };
    uint32_t seg_cols[5] = { C_GREEN, C_CYAN, C_SKY, C_AMBER, C_RED };

    uint32_t tot = 0;
    for (int i = 0; i < 5; i++) tot += seg_vals[i];

    gfx_clear(g, rgb565_hex(0x131d2a));
    if (tot > 0) {
        int x = 0;
        int w = g->w;
        for (int i = 0; i < 5; i++) {
            if (seg_vals[i] == 0) continue;
            int sw = (int)((seg_vals[i] * (uint32_t)w) / tot);
            if (sw < 4) sw = 4;
            if (x + sw > w) sw = w - x;
            gfx_rect_fill(g, x, 0, sw, g->h, rgb565_hex(seg_cols[i]), 255);
            x += sw + 1;
            if (x >= w) break;
        }
    }
    lv_obj_invalidate(g->canvas);
}

static void draw_hunt_modal_graphics(const rf_node_t *n)
{
    /* 1. 24-segment Geiger RSSI proximity bar */
    if (s_hunt_geiger_gfx.px) {
        gfx_buf_t *g = &s_hunt_geiger_gfx;
        gfx_clear(g, rgb565_hex(C_PANEL));
        int rssi = n->cur_rssi;
        if (rssi < -95) rssi = -95;
        if (rssi > -30) rssi = -30;
        int lit = ((rssi + 95) * 24) / 65;
        int slot = g->w / 24;
        int bw = slot - 3;
        if (bw < 6) bw = 6;
        for (int i = 0; i < 24; i++) {
            int bx = 2 + i * slot;
            uint32_t col;
            if (i < 8)       col = C_CYAN;
            else if (i < 15) col = C_GREEN;
            else if (i < 20) col = C_AMBER;
            else             col = C_RED;
            gfx_rect_fill(g, bx, 2, bw, g->h - 4,
                          rgb565_hex(i < lit ? col : 0x162230), 255);
        }
        lv_obj_invalidate(g->canvas);
    }

    /* 2. 32-sample live RSSI oscilloscope */
    if (s_hunt_scope_gfx.px) {
        gfx_buf_t *g = &s_hunt_scope_gfx;
        int w = g->w, h = g->h;
        gfx_clear(g, rgb565_hex(0x070d15));

        const uint16_t c_grid = rgb565_hex(0x132436);
        for (int gy = 1; gy <= 3; gy++) {
            int y = (h * gy) / 4;
            for (int x = 0; x < w; x += 4) gfx_px(g, x, y, c_grid);
        }
        gfx_hline(g, 0, w - 1, h - 1, rgb565_hex(C_BORDER), 255);

        int count = n->hist_count;
        if (count > 0) {
            uint16_t line_col = rgb565_hex(n->cur_rssi >= -58 ? C_GREEN : C_CYAN);
            int pts_x[RF_HIST_LEN], pts_y[RF_HIST_LEN];
            for (int i = 0; i < count; i++) {
                int r = n->rssi_hist[i];
                if (r < -98) r = -98;
                if (r > -28) r = -28;
                int x = (count == 1) ? (w / 2) : (6 + (i * (w - 12)) / (RF_HIST_LEN - 1));
                if (count < RF_HIST_LEN) {
                    x = (w - 6) - ((count - 1 - i) * (w - 12)) / (RF_HIST_LEN - 1);
                }
                int y = (h - 6) - ((r + 98) * (h - 14)) / 70;
                pts_x[i] = x;
                pts_y[i] = y;
            }
            for (int i = 0; i < count - 1; i++) {
                int x0 = pts_x[i], y0 = pts_y[i];
                int x1 = pts_x[i + 1], y1 = pts_y[i + 1];
                int span = x1 - x0;
                if (span <= 0) span = 1;
                for (int x = x0; x <= x1; x++) {
                    int yt = y0 + ((y1 - y0) * (x - x0)) / span;
                    for (int y = yt; y < h - 1; y++) {
                        uint8_t a = (uint8_t)(100 - ((y - yt) * 88) / ((h - yt) > 1 ? (h - yt) : 1));
                        gfx_px_blend(g, x, y, line_col, a);
                    }
                }
                gfx_line(g, x0, y0, x1, y1, line_col, 255);
                gfx_line(g, x0, y0 + 1, x1, y1 + 1, line_col, 160);
            }
            gfx_disc(g, pts_x[count - 1], pts_y[count - 1], 4, line_col, 130);
            gfx_disc(g, pts_x[count - 1], pts_y[count - 1], 2, rgb565_hex(0xffffff), 255);
        }
        lv_obj_invalidate(g->canvas);
    }
}

/* ---------------- widget & styled card helpers ---------------- */

static lv_obj_t *mk_panel(lv_obj_t *parent, int x, int y, int w, int h,
                          uint32_t bg, uint32_t border, int radius)
{
    lv_obj_t *p = lv_obj_create(parent);
    lv_obj_remove_flag(p, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(p, x, y);
    lv_obj_set_size(p, w, h);
    lv_obj_set_style_bg_color(p, lv_color_hex(bg), 0);
    lv_obj_set_style_bg_opa(p, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(p, lv_color_hex(border), 0);
    lv_obj_set_style_border_width(p, 1, 0);
    lv_obj_set_style_radius(p, radius, 0);
    lv_obj_set_style_pad_all(p, 0, 0);
    return p;
}

static lv_obj_t *mk_label(lv_obj_t *parent, const lv_font_t *font, uint32_t color,
                          lv_align_t align, int x, int y, const char *txt)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, font, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_obj_align(l, align, x, y);
    lv_label_set_text(l, txt ? txt : "");
    return l;
}

static lv_obj_t *mk_pill(lv_obj_t *parent, const char *txt, uint32_t color)
{
    lv_obj_t *l = lv_label_create(parent);
    lv_obj_set_style_text_font(l, &lv_font_montserrat_10, 0);
    lv_obj_set_style_text_color(l, lv_color_hex(color), 0);
    lv_obj_set_style_bg_color(l, lv_color_hex(C_PANEL), 0);
    lv_obj_set_style_bg_opa(l, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(l, lv_color_hex(color), 0);
    lv_obj_set_style_border_width(l, 1, 0);
    lv_obj_set_style_radius(l, 4, 0);
    lv_obj_set_style_pad_hor(l, 4, 0);
    lv_obj_set_style_pad_ver(l, 2, 0);
    lv_label_set_text(l, txt);
    return l;
}

static lv_obj_t *mk_scroll_area(lv_obj_t *parent, int x, int y, int w, int h)
{
    lv_obj_t *sc = lv_obj_create(parent);
    lv_obj_set_pos(sc, x, y);
    lv_obj_set_size(sc, w, h);
    lv_obj_set_style_bg_opa(sc, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(sc, 0, 0);
    lv_obj_set_style_pad_all(sc, 0, 0);
    lv_obj_set_style_pad_row(sc, 5, 0);
    lv_obj_set_scroll_dir(sc, LV_DIR_VER);
    lv_obj_set_flex_flow(sc, LV_FLEX_FLOW_COLUMN);
    return sc;
}

static void open_fox_hunt(const uint8_t addr[6], uint8_t kind);

static void card_click_cb(lv_event_t *e)
{
    const dev_card_t *c = (const dev_card_t *)lv_event_get_user_data(e);
    if (c && c->valid) {
        open_fox_hunt(c->addr, c->kind);
    }
}

static void init_card_pool(lv_obj_t *scroll, dev_card_t *pool, int count, uint32_t accent)
{
    for (int i = 0; i < count; i++) {
        dev_card_t *c = &pool[i];
        c->card = lv_obj_create(scroll);
        lv_obj_remove_flag(c->card, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_size(c->card, 306, 44);
        lv_obj_set_style_bg_color(c->card, lv_color_hex(C_CARD), 0);
        lv_obj_set_style_bg_opa(c->card, LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(c->card, lv_color_hex(C_BORDER), 0);
        lv_obj_set_style_border_width(c->card, 1, 0);
        lv_obj_set_style_radius(c->card, 6, 0);
        lv_obj_set_style_pad_all(c->card, 0, 0);
        lv_obj_add_flag(c->card, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_event_cb(c->card, card_click_cb, LV_EVENT_CLICKED, c);

        c->stripe = lv_obj_create(c->card);
        lv_obj_remove_flag(c->stripe, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_pos(c->stripe, 0, 0);
        lv_obj_set_size(c->stripe, 4, 42);
        lv_obj_set_style_bg_color(c->stripe, lv_color_hex(accent), 0);
        lv_obj_set_style_bg_opa(c->stripe, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(c->stripe, 0, 0);
        lv_obj_set_style_radius(c->stripe, 0, 0);

        c->title = lv_label_create(c->card);
        lv_obj_set_pos(c->title, 10, 4);
        lv_obj_set_width(c->title, 184);
        lv_label_set_long_mode(c->title, LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_style_text_font(c->title, &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(c->title, lv_color_hex(C_INK), 0);

        c->meta = lv_label_create(c->card);
        lv_obj_set_pos(c->meta, 10, 24);
        lv_obj_set_width(c->meta, 182);
        lv_label_set_long_mode(c->meta, LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_style_text_font(c->meta, &lv_font_montserrat_10, 0);
        lv_obj_set_style_text_color(c->meta, lv_color_hex(C_SUB), 0);

        c->badge = lv_label_create(c->card);
        lv_obj_set_style_text_font(c->badge, &lv_font_montserrat_10, 0);
        lv_obj_set_style_text_color(c->badge, lv_color_hex(accent), 0);
        lv_obj_set_style_bg_color(c->badge, lv_color_hex(C_PANEL), 0);
        lv_obj_set_style_bg_opa(c->badge, LV_OPA_COVER, 0);
        lv_obj_set_style_border_color(c->badge, lv_color_hex(accent), 0);
        lv_obj_set_style_border_width(c->badge, 1, 0);
        lv_obj_set_style_radius(c->badge, 3, 0);
        lv_obj_set_style_pad_hor(c->badge, 4, 0);
        lv_obj_set_style_pad_ver(c->badge, 1, 0);
        lv_obj_align(c->badge, LV_ALIGN_TOP_RIGHT, -46, 5);

        for (int b = 0; b < 5; b++) {
            int bh = 4 + b * 3;
            lv_obj_t *bar = lv_obj_create(c->card);
            lv_obj_remove_flag(bar, LV_OBJ_FLAG_SCROLLABLE);
            lv_obj_set_size(bar, 4, bh);
            lv_obj_set_pos(bar, 270 + b * 6, 22 - bh);
            lv_obj_set_style_bg_color(bar, lv_color_hex(C_DIM), 0);
            lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
            lv_obj_set_style_border_width(bar, 0, 0);
            lv_obj_set_style_radius(bar, 1, 0);
            c->bars[b] = bar;
        }

        c->rssi_txt = lv_label_create(c->card);
        lv_obj_set_style_text_font(c->rssi_txt, &lv_font_montserrat_10, 0);
        lv_obj_set_style_text_color(c->rssi_txt, lv_color_hex(C_SUB), 0);
        lv_obj_align(c->rssi_txt, LV_ALIGN_BOTTOM_RIGHT, -8, -4);
    }
}

static void set_signal_bars(dev_card_t *c, int8_t rssi, uint32_t on_col)
{
    int lvl = 1;
    if      (rssi >= -52) lvl = 5;
    else if (rssi >= -62) lvl = 4;
    else if (rssi >= -72) lvl = 3;
    else if (rssi >= -82) lvl = 2;

    uint32_t col = (rssi >= -62) ? C_GREEN : (rssi >= -76 ? on_col : C_AMBER);
    for (int b = 0; b < 5; b++) {
        lv_obj_set_style_bg_color(c->bars[b], lv_color_hex(b < lvl ? col : C_DIM), 0);
    }
}

static const char *src_tag(uint8_t source_mask)
{
    uint8_t m = source_mask & 0x3FU;
    switch (m) {
    case 0x01U: return "P4";
    case 0x02U: return "N1";
    case 0x04U: return "N2";
    case 0x08U: return "N3";
    case 0x10U: return "N4";
    case 0x20U: return "N5";
    case 0x03U: return "P4+N1";
    case 0x05U: return "P4+N2";
    case 0x09U: return "P4+N3";
    case 0x11U: return "P4+N4";
    case 0x21U: return "P4+N5";
    case 0x06U: return "N1+N2";
    case 0x0AU: return "N1+N3";
    case 0x0CU: return "N2+N3";
    default:    return (m & 0xFEU) ? "MULTI" : "P4";
    }
}

static const char *auth_short(uint8_t auth)
{
    switch (auth) {
    case 0:  return "OPEN";
    case 1:  return "WEP";
    case 2:  return "WPA";
    case 3:  return "WPA2";
    case 4:  return "WPA/2";
    case 6:  return "WPA3";
    case 7:  return "W2/W3";
    case 9:  return "OWE";
    default: return "WPA2";
    }
}

/* ---------------- navigation & interactions ---------------- */

static void select_tab(int idx)
{
    if (idx < 0 || idx >= TAB_COUNT) return;
    s_active_tab = idx;
    for (int i = 0; i < TAB_COUNT; i++) {
        if (i == idx) lv_obj_remove_flag(s_pages[i], LV_OBJ_FLAG_HIDDEN);
        else          lv_obj_add_flag(s_pages[i], LV_OBJ_FLAG_HIDDEN);

        bool on = (i == idx);
        uint32_t col = s_tab_colors[i];
        lv_obj_set_style_bg_color(s_dock_btns[i], lv_color_hex(on ? 0x0f1a28 : C_DOCK), 0);
        lv_obj_set_style_text_color(s_dock_ico[i], lv_color_hex(on ? col : C_DIM), 0);
        lv_obj_set_style_text_color(s_dock_txt[i], lv_color_hex(on ? C_INK : C_DIM), 0);
        if (on) lv_obj_remove_flag(s_dock_ind[i], LV_OBJ_FLAG_HIDDEN);
        else    lv_obj_add_flag(s_dock_ind[i], LV_OBJ_FLAG_HIDDEN);
    }
}

static void dock_click_cb(lv_event_t *e)
{
    int idx = (int)(intptr_t)lv_event_get_user_data(e);
    select_tab(idx);
    ui_tick_cb(NULL);
}

static void stat_tile_click_cb(lv_event_t *e)
{
    int id = (int)(intptr_t)lv_event_get_user_data(e);
    if (id == 0 || id == 1) {
        select_tab(2); /* WIFI */
    } else if (id == 2) {
        select_tab(3); /* BLE */
    } else {
        select_tab(4); /* NODES */
    }
    ui_tick_cb(NULL);
}

static void surv_card_click_cb(lv_event_t *e)
{
    (void)e;
    if (s_last_surv_hit.valid) {
        open_fox_hunt(s_last_surv_hit.addr, s_last_surv_hit.rf_kind);
    } else {
        select_tab(5); /* SEC */
        ui_tick_cb(NULL);
    }
}

static void rec_cb(lv_event_t *e)
{
    (void)e;
    if (wardrive_running()) wardrive_stop();
    else                    wardrive_start();
    ui_tick_cb(NULL);
}

static void snap_btn_cb(lv_event_t *e)
{
    (void)e;
    save_screenshot_bmp();
}

static void export_json_cb(lv_event_t *e)
{
    (void)e;
    char fname[36];
    if (rf_intel_export_json(fname, sizeof(fname)) == ESP_OK) {
        char msg[48];
        snprintf(msg, sizeof(msg), "SAVED %s", fname);
        show_toast(msg, C_CYAN);
    } else {
        show_toast("JSON EXPORT FAILED", C_RED);
    }
}

static void wifi_sort_cb(lv_event_t *e)
{
    (void)e;
    s_wifi_sort_rssi = !s_wifi_sort_rssi;
    lv_label_set_text(s_wifi_sort_lbl, s_wifi_sort_rssi ? "SORT:RSSI" : "SORT:NEW");
    ui_tick_cb(NULL);
}

static void ble_sort_cb(lv_event_t *e)
{
    (void)e;
    s_ble_sort_rssi = !s_ble_sort_rssi;
    lv_label_set_text(s_ble_sort_lbl, s_ble_sort_rssi ? "RSSI" : "NEW");
    ui_tick_cb(NULL);
}

static void refresh_hunt_modal(void)
{
    if (!s_hunt_open || !s_hunt_modal) return;
    rf_node_t n;
    if (!rf_intel_find(s_hunt_addr, s_hunt_kind, &n)) return;

    char b[96];
    if (n.name[0]) snprintf(b, sizeof(b), "%s", n.name);
    else snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X",
                  n.addr[0], n.addr[1], n.addr[2], n.addr[3], n.addr[4], n.addr[5]);
    lv_label_set_text(s_hunt_title, b);

    snprintf(b, sizeof(b), "%s  %02X:%02X:%02X:%02X:%02X:%02X  CH%u [%s]",
             n.vendor ? n.vendor : "Unknown",
             n.addr[0], n.addr[1], n.addr[2], n.addr[3], n.addr[4], n.addr[5],
             (unsigned)n.channel, src_tag(n.source_mask));
    lv_label_set_text(s_hunt_meta, b);

    snprintf(b, sizeof(b), "%d dBm", (int)n.cur_rssi);
    lv_label_set_text(s_hunt_rssi, b);
    lv_obj_set_style_text_color(s_hunt_rssi,
        lv_color_hex(n.cur_rssi >= -58 ? C_GREEN : (n.cur_rssi >= -74 ? C_CYAN : C_AMBER)), 0);

    uint32_t age = (uint32_t)(esp_timer_get_time() / 1000000ULL) - n.last_s;
    int delta = (int)n.cur_rssi - (int)n.prev_rssi;
    if (age > 25) {
        snprintf(b, sizeof(b), "STALE %lus", (unsigned long)age);
        lv_obj_set_style_text_color(s_hunt_trend, lv_color_hex(C_AMBER), 0);
        lv_obj_set_style_border_color(s_hunt_trend, lv_color_hex(C_AMBER), 0);
    } else if (delta >= 2) {
        snprintf(b, sizeof(b), "CLOSER +%d dB", delta);
        lv_obj_set_style_text_color(s_hunt_trend, lv_color_hex(C_GREEN), 0);
        lv_obj_set_style_border_color(s_hunt_trend, lv_color_hex(C_GREEN), 0);
    } else if (delta <= -2) {
        snprintf(b, sizeof(b), "FARTHER %d dB", delta);
        lv_obj_set_style_text_color(s_hunt_trend, lv_color_hex(C_SKY), 0);
        lv_obj_set_style_border_color(s_hunt_trend, lv_color_hex(C_SKY), 0);
    } else {
        snprintf(b, sizeof(b), "LOCKED");
        lv_obj_set_style_text_color(s_hunt_trend, lv_color_hex(C_CYAN), 0);
        lv_obj_set_style_border_color(s_hunt_trend, lv_color_hex(C_CYAN), 0);
    }
    lv_label_set_text(s_hunt_trend, b);

    snprintf(b, sizeof(b), "MIN %d   MAX %d   SEEN x%lu",
             (int)n.min_rssi, (int)n.max_rssi, (unsigned long)n.seen_count);
    lv_label_set_text(s_hunt_stats, b);

    bool alert = (n.flags & (RF_FLAG_EVIL_TWIN | RF_FLAG_WATCHLIST | RF_FLAG_OPEN_WIFI)) != 0;
    lv_obj_set_style_border_color(s_hunt_modal, lv_color_hex(alert ? C_RED : C_CYAN), 0);

    draw_hunt_modal_graphics(&n);
}

static void open_fox_hunt(const uint8_t addr[6], uint8_t kind)
{
    memcpy(s_hunt_addr, addr, 6);
    s_hunt_kind = kind;
    s_hunt_open = true;
    lv_obj_remove_flag(s_hunt_modal, LV_OBJ_FLAG_HIDDEN);
    refresh_hunt_modal();
}

static void close_hunt_cb(lv_event_t *e)
{
    (void)e;
    s_hunt_open = false;
    lv_obj_add_flag(s_hunt_modal, LV_OBJ_FLAG_HIDDEN);
}

static void refresh_gps_modal(void)
{
    if (!s_gps_open || !s_gps_modal) return;

    gps_diag_t d;
    gps_get_diag(&d);
    char b[256];

    bool ant_open  = (strstr(d.antenna, "OPEN") != NULL);
    bool ant_short = (strstr(d.antenna, "SHORT") != NULL);
    uint32_t scol  = C_DIM;
    const char *pstr = "OFFLINE";

    if (ant_open || ant_short) {
        scol = C_RED;
        pstr = ant_open ? "ANT OPEN!" : "ANT SHORT!";
    } else if (d.has_fix) {
        scol = C_GREEN;
        pstr = (d.fix_qual >= 2) ? "DGPS FIX" : "3D FIX";
    } else if (d.online) {
        scol = (d.max_snr >= 28) ? C_CYAN : C_AMBER;
        pstr = (d.sats_with_snr > 0) ? "ACQUIRING" : "NO SKY";
    }

    lv_label_set_text(s_gps_m_pill, pstr);
    lv_obj_set_style_text_color(s_gps_m_pill, lv_color_hex(scol), 0);
    lv_obj_set_style_border_color(s_gps_m_pill, lv_color_hex(scol), 0);
    lv_obj_set_style_border_color(s_gps_modal, lv_color_hex(scol == C_DIM ? C_BORDER : scol), 0);

    snprintf(b, sizeof(b), "SATS: %u TRK / %u VIEW (%u SIG)   PEAK: %u dB",
             (unsigned)d.sats_tracked, (unsigned)d.sats_in_view,
             (unsigned)d.sats_with_snr, (unsigned)d.max_snr);
    lv_label_set_text(s_gps_m_state, b);
    lv_obj_set_style_text_color(s_gps_m_state, lv_color_hex(d.has_fix ? C_GREEN : C_INK), 0);

    if (d.has_fix) {
        alpr_nearest_t near = {0};
        bool hp = alpr_db_nearest(d.lat, d.lon, &near);
        if (hp) {
            snprintf(b, sizeof(b), "LAT %.6f  LON %.6f\nALT %.0fm  HDOP %.1f  NEAR ALPR: %lum %s",
                     d.lat, d.lon, d.alt_m, d.hdop,
                     (unsigned long)near.dist_m, near.cardinal);
        } else {
            snprintf(b, sizeof(b), "LAT %.6f  LON %.6f\nALT %.0fm  HDOP %.1f  POIS: %lu",
                     d.lat, d.lon, d.alt_m, d.hdop, (unsigned long)alpr_db_count());
        }
    } else if (d.online) {
        snprintf(b, sizeof(b),
                 "NO FIX YET (need 4+ sats >= 30 dB-Hz)\n"
                 "ANT: %s  HDOP: %.1f  Keep patch clear of SPI/C5!",
                 d.antenna[0] ? d.antenna : "--", d.hdop);
    } else {
        snprintf(b, sizeof(b), "NO NMEA STREAM ON UART1\nCheck 3V3 / GND / TX->GPIO48");
    }
    lv_label_set_text(s_gps_m_pos, b);

    snprintf(b, sizeof(b), "GPIO%d @ %d  RX:%luB  GGA:%lu RMC:%lu BAD:%lu",
             d.rx_pin, d.baud, (unsigned long)d.rx_bytes,
             (unsigned long)d.gga_cnt, (unsigned long)d.rmc_cnt,
             (unsigned long)d.bad_cksum);
    lv_label_set_text(s_gps_m_uart, b);

    /* 12-bar satellite SNR chart (0..50 dB-Hz, 30 dB lock threshold line) */
    if (s_gps_snr_gfx.px) {
        gfx_buf_t *g = &s_gps_snr_gfx;
        int w = g->w, h = g->h;
        gfx_clear(g, rgb565_hex(0x070d15));

        /* 30 dB-Hz lock target guide line */
        int y30 = (h - 3) - (30 * (h - 8)) / 50;
        for (int x = 0; x < w; x += 4) {
            gfx_px(g, x, y30, rgb565_hex(C_GREEN));
        }
        gfx_hline(g, 0, w - 1, h - 1, rgb565_hex(C_BORDER), 255);

        int slot = w / 12;
        int bw = slot - 4;
        if (bw < 8) bw = 8;
        int x0 = (w - slot * 12) / 2 + 2;

        char lbls[128];
        int lo = 0;
        for (int i = 0; i < 12; i++) {
            int bx = x0 + i * slot;
            gfx_rect_fill(g, bx, 4, bw, h - 6, rgb565_hex(0x131e2c), 255);
            if (i < (int)d.sat_cnt) {
                int snr = d.sat_snr[i];
                if (snr > 50) snr = 50;
                int bh = (snr * (h - 8)) / 50;
                if (snr > 0 && bh < 3) bh = 3;
                uint32_t col = (snr >= 32) ? C_GREEN : (snr >= 24 ? C_CYAN : (snr > 0 ? C_AMBER : C_DIM));
                if (bh > 0) {
                    gfx_rect_fill(g, bx, (h - 2) - bh, bw, bh, rgb565_hex(col), 255);
                }
                if (i < 6 && lo + 18 < (int)sizeof(lbls)) {
                    lo += snprintf(lbls + lo, sizeof(lbls) - (size_t)lo,
                                   "%s%c%02u:%u", i ? " " : "",
                                   d.sat_sys[i], (unsigned)d.sat_prn[i], (unsigned)d.sat_snr[i]);
                }
            }
        }
        if (lo == 0) snprintf(lbls, sizeof(lbls), "Waiting for $GPGSV / $BDGSV satellite SNR...");
        lv_label_set_text(s_gps_m_bars_lbl, lbls);
        lv_obj_invalidate(g->canvas);
    }

    static char raw[6][GPS_RAW_LINE_MAX];
    size_t n = gps_copy_raw_lines(raw, 5);
    char nbuf[512];
    int no = 0;
    for (size_t i = 0; i < n && no + 80 < (int)sizeof(nbuf); i++) {
        no += snprintf(nbuf + no, sizeof(nbuf) - (size_t)no, "%.52s\n", raw[i]);
    }
    if (no == 0) snprintf(nbuf, sizeof(nbuf), "(no NMEA sentences received yet)");
    lv_label_set_text(s_gps_m_nmea, nbuf);
}

static void open_gps_modal_cb(lv_event_t *e)
{
    (void)e;
    s_hunt_open = false;
    if (s_hunt_modal) lv_obj_add_flag(s_hunt_modal, LV_OBJ_FLAG_HIDDEN);
    s_gps_open = true;
    if (s_gps_modal) lv_obj_remove_flag(s_gps_modal, LV_OBJ_FLAG_HIDDEN);
    refresh_gps_modal();
}

static void close_gps_modal_cb(lv_event_t *e)
{
    (void)e;
    s_gps_open = false;
    if (s_gps_modal) lv_obj_add_flag(s_gps_modal, LV_OBJ_FLAG_HIDDEN);
}

/* ---------------- page builders ---------------- */

static lv_obj_t *mk_action_pill(lv_obj_t *parent, const char *txt, uint32_t col,
                                lv_event_cb_t cb, lv_obj_t **out_lbl)
{
    lv_obj_t *btn = lv_button_create(parent);
    lv_obj_set_style_bg_color(btn, lv_color_hex(C_CARD), 0);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(btn, lv_color_hex(col), 0);
    lv_obj_set_style_border_width(btn, 1, 0);
    lv_obj_set_style_radius(btn, 4, 0);
    lv_obj_set_style_shadow_width(btn, 0, 0);
    lv_obj_set_style_pad_hor(btn, 6, 0);
    lv_obj_set_style_pad_ver(btn, 2, 0);
    if (cb) lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *l = mk_label(btn, &lv_font_montserrat_10, col, LV_ALIGN_CENTER, 0, 0, txt);
    if (out_lbl) *out_lbl = l;
    return btn;
}

static void build_top_bar(lv_obj_t *scr)
{
    lv_obj_t *hdr = mk_panel(scr, 0, 0, LCD_H_RES, HDR_H, C_HDR, C_BORDER, 0);
    lv_obj_set_style_border_side(hdr, LV_BORDER_SIDE_BOTTOM, 0);

    s_hdr_rec_dot = lv_obj_create(hdr);
    lv_obj_remove_flag(s_hdr_rec_dot, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(s_hdr_rec_dot, 8, 8);
    lv_obj_align(s_hdr_rec_dot, LV_ALIGN_LEFT_MID, 6, 0);
    lv_obj_set_style_radius(s_hdr_rec_dot, 4, 0);
    lv_obj_set_style_border_width(s_hdr_rec_dot, 0, 0);
    lv_obj_set_style_bg_color(s_hdr_rec_dot, lv_color_hex(C_RED), 0);
    lv_obj_set_style_bg_opa(s_hdr_rec_dot, LV_OPA_COVER, 0);

    s_hdr_clock = mk_label(hdr, &lv_font_montserrat_12, C_INK,
                           LV_ALIGN_LEFT_MID, 16, 0, "00:00:00");

    lv_obj_t *pills = lv_obj_create(hdr);
    lv_obj_remove_flag(pills, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(pills, 222, 24);
    lv_obj_set_pos(pills, 64, 3);
    lv_obj_set_style_bg_opa(pills, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(pills, 0, 0);
    lv_obj_set_style_pad_all(pills, 0, 0);
    lv_obj_set_style_pad_column(pills, 1, 0);
    lv_obj_set_flex_flow(pills, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(pills, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    s_pill_c6  = mk_pill(pills, "C6",  C_DIM);
    s_pill_c5  = mk_pill(pills, "C5",  C_DIM);
    s_pill_nrf = mk_pill(pills, "NRF", C_DIM);
    s_pill_n1  = mk_pill(pills, "N1",  C_DIM);
    s_pill_n2  = mk_pill(pills, "N2",  C_DIM);
    s_pill_n3  = mk_pill(pills, "N3",  C_DIM);
    s_pill_n4  = mk_pill(pills, "N4",  C_DIM);
    s_pill_n5  = mk_pill(pills, "N5",  C_DIM);
    s_pill_gps = mk_pill(pills, "GPS", C_DIM);
    lv_obj_add_flag(s_pill_gps, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_pill_gps, open_gps_modal_cb, LV_EVENT_CLICKED, NULL);
    s_pill_sd  = mk_pill(pills, "SD",  C_DIM);
    lv_obj_t *hpills[10] = { s_pill_c6, s_pill_c5, s_pill_nrf, s_pill_n1, s_pill_n2, s_pill_n3, s_pill_n4, s_pill_n5, s_pill_gps, s_pill_sd };
    for (int i = 0; i < 10; i++) lv_obj_set_style_pad_hor(hpills[i], 1, 0);

    lv_obj_t *snap = mk_action_pill(hdr, LV_SYMBOL_IMAGE, C_CYAN, snap_btn_cb, NULL);
    lv_obj_set_pos(snap, 288, 4);
    lv_obj_set_size(snap, 26, 21);
}

static void hot_row_click_cb(lv_event_t *e)
{
    const hot_row_t *r = (const hot_row_t *)lv_event_get_user_data(e);
    if (r && r->valid) {
        open_fox_hunt(r->addr, r->kind);
    }
}

static void eth_scan_cb(lv_event_t *e)
{
    (void)e;
    eth_tools_trigger_lan_scan();
    show_toast("LAN ARP SCAN...", C_TEAL);
    ui_tick_cb(NULL);
}

static void eth_ping_cb(lv_event_t *e)
{
    (void)e;
    eth_tools_trigger_ping_gw();
    show_toast("PINGING GW...", C_CYAN);
    ui_tick_cb(NULL);
}

static void eth_http_cb(lv_event_t *e)
{
    (void)e;
    eth_status_t es;
    eth_tools_get_status(&es);
    esp_err_t err = eth_tools_set_http(!es.http_running);
    if (err == ESP_OK) {
        show_toast(!es.http_running ? "WEB SERVER ON :80" : "WEB SERVER OFF", C_GREEN);
    } else {
        show_toast("WEB SERVER ERR", C_RED);
    }
    ui_tick_cb(NULL);
}

static void usb_cycle_cb(lv_event_t *e)
{
    (void)e;
    usb_tools_cycle_port();
    show_toast("CYCLING USB PWR", C_AMBER);
}

static void build_bottom_dock(lv_obj_t *scr)
{
    static const char *icons[TAB_COUNT] = {
        LV_SYMBOL_GPS, LV_SYMBOL_BARS, LV_SYMBOL_WIFI,
        LV_SYMBOL_BLUETOOTH, LV_SYMBOL_SHUFFLE, LV_SYMBOL_EYE_OPEN,
        LV_SYMBOL_USB
    };
    static const char *names[TAB_COUNT] = { "OPS", "FALL", "WIFI", "BLE", "NODES", "SEC", "NET" };

    lv_obj_t *dock = mk_panel(scr, 0, LCD_V_RES - DOCK_H, LCD_H_RES, DOCK_H,
                              C_DOCK, C_BORDER, 0);
    lv_obj_set_style_border_side(dock, LV_BORDER_SIDE_TOP, 0);

    int bw = LCD_H_RES / TAB_COUNT; /* 45 px x 7 = 315 px */
    int left_pad = (LCD_H_RES - bw * TAB_COUNT) / 2;
    for (int i = 0; i < TAB_COUNT; i++) {
        lv_obj_t *btn = lv_button_create(dock);
        lv_obj_set_pos(btn, left_pad + i * bw, 1);
        lv_obj_set_size(btn, bw, DOCK_H - 1);
        lv_obj_set_style_bg_color(btn, lv_color_hex(C_DOCK), 0);
        lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(btn, 0, 0);
        lv_obj_set_style_shadow_width(btn, 0, 0);
        lv_obj_set_style_radius(btn, 0, 0);
        lv_obj_set_style_pad_all(btn, 0, 0);
        lv_obj_add_event_cb(btn, dock_click_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);

        lv_obj_t *ind = lv_obj_create(btn);
        lv_obj_remove_flag(ind, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_pos(ind, 6, 0);
        lv_obj_set_size(ind, bw - 12, 3);
        lv_obj_set_style_bg_color(ind, lv_color_hex(s_tab_colors[i]), 0);
        lv_obj_set_style_bg_opa(ind, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(ind, 0, 0);
        lv_obj_set_style_radius(ind, 2, 0);

        lv_obj_t *ico = mk_label(btn, &lv_font_montserrat_14, C_DIM,
                                 LV_ALIGN_TOP_MID, 0, 6, icons[i]);
        lv_obj_t *txt = mk_label(btn, &lv_font_montserrat_10, C_DIM,
                                 LV_ALIGN_BOTTOM_MID, 0, -4, names[i]);

        s_dock_btns[i] = btn;
        s_dock_ind[i]  = ind;
        s_dock_ico[i]  = ico;
        s_dock_txt[i]  = txt;
    }
}

static void build_ops_page(lv_obj_t *page)
{
    /* 1. High-visibility Surveillance & ALPR Hero Card (116 px tall) */
    s_surv_card = mk_panel(page, 6, 6, 308, 116, C_CARD, C_BORDER, 8);
    lv_obj_set_style_border_width(s_surv_card, 2, 0);
    lv_obj_add_event_cb(s_surv_card, surv_card_click_cb, LV_EVENT_CLICKED, NULL);
    s_surv_stripe = mk_panel(s_surv_card, 0, 0, 6, 112, C_GREEN, C_GREEN, 0);
    lv_obj_set_style_border_width(s_surv_stripe, 0, 0);
    lv_obj_remove_flag(s_surv_stripe, LV_OBJ_FLAG_CLICKABLE);

    s_surv_head = mk_label(s_surv_card, &lv_font_montserrat_14, C_INK,
                           LV_ALIGN_TOP_LEFT, 12, 7, "SURVEILLANCE");
    lv_label_set_long_mode(s_surv_head, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_width(s_surv_head, 200);

    s_surv_pill = mk_pill(s_surv_card, "ALL CLEAR", C_GREEN);
    lv_obj_align(s_surv_pill, LV_ALIGN_TOP_RIGHT, -8, 6);

    s_surv_body = mk_label(s_surv_card, &lv_font_montserrat_12, C_SUB,
                           LV_ALIGN_TOP_LEFT, 12, 28, "WAIT GPS | 0 ALPR POIS");
    lv_label_set_long_mode(s_surv_body, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_width(s_surv_body, 286);

    static const char    *s_names[4] = { "FLOCK", "AXON", "FLEET", "RAVEN" };
    static const uint32_t s_accts[4] = { C_AMBER, C_RED, C_SKY, C_MAGENTA };
    for (int i = 0; i < 4; i++) {
        lv_obj_t *box = mk_panel(s_surv_card, 12 + i * 74, 50, 70, 58, C_BG, C_BORDER, 6);
        lv_obj_remove_flag(box, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_t *top = mk_panel(box, 0, 0, 68, 3, s_accts[i], s_accts[i], 0);
        lv_obj_set_style_border_width(top, 0, 0);
        lv_obj_remove_flag(top, LV_OBJ_FLAG_CLICKABLE);
        s_surv_box[i] = box;
        s_surv_lbl[i] = mk_label(box, &lv_font_montserrat_12, s_accts[i],
                                 LV_ALIGN_TOP_MID, 0, 8, s_names[i]);
        s_surv_cnt[i] = mk_label(box, &lv_font_montserrat_20, C_SUB,
                                 LV_ALIGN_BOTTOM_MID, 0, -6, "0");
    }

    /* 2. 2x2 Grid of LIVE IN-RANGE Protocol Tiles (30 s window) */
    static const char    *caps[4] = { "WIFI 2.4G", "WIFI 5G", "BLE 5 LIVE", "NODES" };
    static const uint32_t cols[4] = { C_CYAN, C_SKY, C_MAGENTA, C_AMBER };
    for (int i = 0; i < 4; i++) {
        int tx = (i % 2 == 0) ? 6 : 163;
        int ty = 128 + (i / 2) * 46;
        lv_obj_t *sc = mk_panel(page, tx, ty, 151, 42, C_PANEL, C_BORDER, 6);
        lv_obj_add_event_cb(sc, stat_tile_click_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        mk_panel(sc, 0, 0, 4, 40, cols[i], cols[i], 0);
        mk_label(sc, &lv_font_montserrat_10, cols[i], LV_ALIGN_TOP_LEFT, 9, 4, caps[i]);
        if (i == 0) {
            s_stat_sub_wifi = mk_label(sc, &lv_font_montserrat_10, C_SUB,
                                       LV_ALIGN_BOTTOM_LEFT, 9, -8, "TOT:0");
        } else if (i == 3) {
            s_stat_sub_nodes = mk_label(sc, &lv_font_montserrat_10, C_SUB,
                                        LV_ALIGN_BOTTOM_LEFT, 9, -8, "WAIT N1-3");
        }
        s_stat_val[i] = mk_label(sc, &lv_font_montserrat_20, C_INK,
                                 LV_ALIGN_RIGHT_MID, -8, -1, "0");

        lv_obj_t *track = mk_panel(sc, 9, 36, 133, 3, 0x13202e, 0x13202e, 1);
        lv_obj_set_style_border_width(track, 0, 0);
        s_stat_bar[i] = mk_panel(track, 0, 0, 4, 3, cols[i], cols[i], 1);
        lv_obj_set_style_border_width(s_stat_bar[i], 0, 0);
    }

    /* 3. Closest Live Signals (30 s window) -- tap any row to Fox-Hunt */
    lv_obj_t *ac = mk_panel(page, 6, 222, 308, 90, C_PANEL, C_BORDER, 8);
    mk_label(ac, &lv_font_montserrat_10, C_CYAN, LV_ALIGN_TOP_LEFT, 8, 3, "CLOSEST LIVE (30s)");
    s_act_meta = mk_label(ac, &lv_font_montserrat_10, C_SUB,
                          LV_ALIGN_TOP_RIGHT, -8, 3, "LIVE:0  LOG:0");
    s_hot_empty = mk_label(ac, &lv_font_montserrat_10, C_DIM,
                           LV_ALIGN_CENTER, 0, 7, "scanning live RF...");

    for (int i = 0; i < 3; i++) {
        hot_row_t *r = &s_hot_rows[i];
        r->row = mk_panel(ac, 6, 18 + i * 23, 296, 21, C_CARD, C_BORDER, 4);
        lv_obj_add_event_cb(r->row, hot_row_click_cb, LV_EVENT_CLICKED, r);
        lv_obj_add_flag(r->row, LV_OBJ_FLAG_HIDDEN);

        r->stripe = mk_panel(r->row, 0, 0, 3, 19, C_CYAN, C_CYAN, 0);
        lv_obj_set_style_border_width(r->stripe, 0, 0);

        r->badge = lv_label_create(r->row);
        lv_obj_set_pos(r->badge, 7, 3);
        lv_obj_set_style_text_font(r->badge, &lv_font_montserrat_10, 0);
        lv_obj_set_style_text_color(r->badge, lv_color_hex(C_CYAN), 0);
        lv_label_set_text(r->badge, "---");

        r->title = lv_label_create(r->row);
        lv_obj_set_pos(r->title, 44, 3);
        lv_obj_set_width(r->title, 174);
        lv_label_set_long_mode(r->title, LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_style_text_font(r->title, &lv_font_montserrat_10, 0);
        lv_obj_set_style_text_color(r->title, lv_color_hex(C_INK), 0);
        lv_label_set_text(r->title, "");

        r->meta = lv_label_create(r->row);
        lv_obj_align(r->meta, LV_ALIGN_RIGHT_MID, -6, 0);
        lv_obj_set_style_text_font(r->meta, &lv_font_montserrat_10, 0);
        lv_obj_set_style_text_color(r->meta, lv_color_hex(C_SUB), 0);
        lv_label_set_text(r->meta, "");
    }

    /* 4. Radio + GPS Status Row (4 live hardware tiles; tap GPS for Antenna Tuner) */
    lv_obj_t *c6c = mk_panel(page, 6, 316, 74, 34, C_CARD, C_BORDER, 6);
    mk_panel(c6c, 0, 0, 3, 32, C_CYAN, C_CYAN, 0);
    s_c6_title = mk_label(c6c, &lv_font_montserrat_10, C_CYAN, LV_ALIGN_TOP_LEFT, 6, 3, "C6 2.4G");
    s_c6_sub = mk_label(c6c, &lv_font_montserrat_10, C_INK,
                        LV_ALIGN_BOTTOM_LEFT, 6, -3, "WAIT");

    lv_obj_t *c5c = mk_panel(page, 84, 316, 74, 34, C_CARD, C_BORDER, 6);
    mk_panel(c5c, 0, 0, 3, 32, C_AMBER, C_AMBER, 0);
    mk_label(c5c, &lv_font_montserrat_10, C_AMBER, LV_ALIGN_TOP_LEFT, 6, 3, "C5 5GHZ");
    s_c5_sub = mk_label(c5c, &lv_font_montserrat_10, C_AMBER,
                        LV_ALIGN_BOTTOM_LEFT, 6, -3, "WAIT");

    lv_obj_t *nrfc = mk_panel(page, 162, 316, 74, 34, C_CARD, C_BORDER, 6);
    mk_panel(nrfc, 0, 0, 3, 32, C_MAGENTA, C_MAGENTA, 0);
    mk_label(nrfc, &lv_font_montserrat_10, C_MAGENTA, LV_ALIGN_TOP_LEFT, 6, 3, "NRF BLE");
    s_nrf_sub = mk_label(nrfc, &lv_font_montserrat_10, C_AMBER,
                         LV_ALIGN_BOTTOM_LEFT, 6, -3, "WAIT");

    s_gps_card = mk_panel(page, 240, 316, 74, 34, C_CARD, C_BORDER, 6);
    lv_obj_add_event_cb(s_gps_card, open_gps_modal_cb, LV_EVENT_CLICKED, NULL);
    s_gps_stripe = mk_panel(s_gps_card, 0, 0, 3, 32, C_DIM, C_DIM, 0);
    lv_obj_set_style_border_width(s_gps_stripe, 0, 0);
    lv_obj_remove_flag(s_gps_stripe, LV_OBJ_FLAG_CLICKABLE);
    s_gps_title = mk_label(s_gps_card, &lv_font_montserrat_10, C_SUB,
                           LV_ALIGN_TOP_LEFT, 6, 2, "GPS --");
    s_gps_sub = mk_label(s_gps_card, &lv_font_montserrat_10, C_DIM,
                         LV_ALIGN_BOTTOM_LEFT, 6, -6, "WAIT");
    lv_obj_t *gtrack = mk_panel(s_gps_card, 6, 28, 62, 3, 0x13202e, 0x13202e, 1);
    lv_obj_set_style_border_width(gtrack, 0, 0);
    lv_obj_remove_flag(gtrack, LV_OBJ_FLAG_CLICKABLE);
    s_gps_bar = mk_panel(gtrack, 0, 0, 2, 3, C_DIM, C_DIM, 1);
    lv_obj_set_style_border_width(s_gps_bar, 0, 0);
    lv_obj_remove_flag(s_gps_bar, LV_OBJ_FLAG_CLICKABLE);

    s_rec_btn = lv_button_create(page);
    lv_obj_set_pos(s_rec_btn, 6, 354);
    lv_obj_set_size(s_rec_btn, 112, 48);
    lv_obj_set_style_bg_color(s_rec_btn, lv_color_hex(C_CARD), 0);
    lv_obj_set_style_border_color(s_rec_btn, lv_color_hex(C_MAGENTA), 0);
    lv_obj_set_style_border_width(s_rec_btn, 2, 0);
    lv_obj_set_style_radius(s_rec_btn, 8, 0);
    lv_obj_add_event_cb(s_rec_btn, rec_cb, LV_EVENT_CLICKED, NULL);
    s_rec_btn_lbl = mk_label(s_rec_btn, &lv_font_montserrat_16, C_MAGENTA,
                             LV_ALIGN_CENTER, 0, 0, LV_SYMBOL_PLAY " REC");

    lv_obj_t *scard = mk_panel(page, 124, 354, 190, 48, C_CARD, C_BORDER, 8);
    lv_obj_add_event_cb(scard, open_gps_modal_cb, LV_EVENT_CLICKED, NULL);
    s_sess_lbl = mk_label(scard, &lv_font_montserrat_12, C_INK,
                          LV_ALIGN_TOP_LEFT, 8, 5, "booting...");
    lv_label_set_long_mode(s_sess_lbl, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_width(s_sess_lbl, 174);
}

static void build_waterfall_page(lv_obj_t *page)
{
    lv_obj_t *tc = mk_panel(page, 6, 6, 308, 76, C_PANEL, C_BORDER, 8);
    mk_label(tc, &lv_font_montserrat_10, C_VIOLET, LV_ALIGN_TOP_LEFT, 8, 4, "DUAL-BAND LIVE");
    s_wf_advisor = mk_label(tc, &lv_font_montserrat_10, C_GREEN,
                            LV_ALIGN_TOP_RIGHT, -8, 4, "BEST 2.4:-- 5G:--");
    if (gfx_create(&s_wf_spec_gfx, tc, 296, 48)) {
        lv_obj_set_pos(s_wf_spec_gfx.canvas, 6, 22);
    }

    lv_obj_t *wc = mk_panel(page, 6, 88, 308, 314, C_PANEL, C_VIOLET, 8);
    mk_label(wc, &lv_font_montserrat_10, C_VIOLET, LV_ALIGN_TOP_LEFT, 8, 4,
             "SDR SPECTROGRAM WATERFALL");
    mk_label(wc, &lv_font_montserrat_10, C_SUB, LV_ALIGN_TOP_RIGHT, -8, 4, "400ms/ROW");
    if (gfx_create(&s_wf_gfx, wc, 296, 270)) {
        gfx_clear(&s_wf_gfx, rgb565_hex(C_BG));
        lv_obj_set_pos(s_wf_gfx.canvas, 6, 22);
    }
    mk_label(wc, &lv_font_montserrat_10, C_DIM, LV_ALIGN_BOTTOM_LEFT, 8, -4,
             "2.4G CH1-14        |        5G UNII");
}

static void build_wifi_page(lv_obj_t *page)
{
    lv_obj_t *sc = mk_panel(page, 6, 6, 308, 120, C_PANEL, C_BORDER, 8);
    s_wifi_hdr = mk_label(sc, &lv_font_montserrat_12, C_CYAN,
                          LV_ALIGN_TOP_LEFT, 8, 4, "0 AP (5G: 0)");
    lv_obj_t *sb = mk_action_pill(sc, "SORT:RSSI", C_CYAN, wifi_sort_cb, &s_wifi_sort_lbl);
    lv_obj_align(sb, LV_ALIGN_TOP_RIGHT, -6, 3);
    lv_obj_set_height(sb, 18);

    if (gfx_create(&s_wifi_spec_gfx, sc, 296, 76)) {
        lv_obj_set_pos(s_wifi_spec_gfx.canvas, 6, 24);
    }
    mk_label(sc, &lv_font_montserrat_10, C_DIM, LV_ALIGN_BOTTOM_LEFT, 8, -3,
             "CH 1     6     11     |   36   64   100   149");

    lv_obj_t *list = mk_scroll_area(page, 6, 132, 308, PAGE_H - 136);
    s_wifi_empty = mk_label(list, &lv_font_montserrat_12, C_DIM,
                            LV_ALIGN_CENTER, 0, 20, "scanning 2.4G + 5G channels...");
    init_card_pool(list, s_wifi_cards, CARD_POOL, C_CYAN);
}

static void build_ble_page(lv_obj_t *page)
{
    lv_obj_t *pc = mk_panel(page, 6, 6, 308, 90, C_PANEL, C_BORDER, 8);
    s_ble_hdr = mk_label(pc, &lv_font_montserrat_12, C_MAGENTA,
                         LV_ALIGN_TOP_LEFT, 8, 4, "0 DEVS");
    lv_obj_t *sb = mk_action_pill(pc, "SORT:RSSI", C_MAGENTA, ble_sort_cb, &s_ble_sort_lbl);
    lv_obj_align(sb, LV_ALIGN_TOP_RIGHT, -6, 3);
    lv_obj_set_height(sb, 18);

    if (gfx_create(&s_ble_prox_gfx, pc, 296, 50)) {
        lv_obj_set_pos(s_ble_prox_gfx.canvas, 6, 28);
        mk_label(s_ble_prox_gfx.canvas, &lv_font_montserrat_10, C_GREEN,
                 LV_ALIGN_TOP_LEFT, 2, 2, "NEAR >60");
        mk_label(s_ble_prox_gfx.canvas, &lv_font_montserrat_10, C_MAGENTA,
                 LV_ALIGN_LEFT_MID, 2, 0, "MID 60-78");
        mk_label(s_ble_prox_gfx.canvas, &lv_font_montserrat_10, C_SKY,
                 LV_ALIGN_BOTTOM_LEFT, 2, -2, "FAR  <78");
    }

    lv_obj_t *list = mk_scroll_area(page, 6, 102, 308, PAGE_H - 106);
    s_ble_empty = mk_label(list, &lv_font_montserrat_12, C_DIM,
                           LV_ALIGN_CENTER, 0, 20, "scanning BLE via P4 nRF + Nodes...");
    init_card_pool(list, s_ble_cards, CARD_POOL, C_MAGENTA);
}

static void build_nodes_page(lv_obj_t *page)
{
    lv_obj_t *hc = mk_panel(page, 6, 4, 308, 206, C_PANEL, C_BORDER, 8);
    mk_label(hc, &lv_font_montserrat_12, C_AMBER, LV_ALIGN_TOP_LEFT, 8, 4, "C5 ESP-NOW HUB (5G+2G)");
    s_hub_badge = mk_pill(hc, "WAIT HUB", C_AMBER);
    lv_obj_align(s_hub_badge, LV_ALIGN_TOP_RIGHT, -6, 3);

    static const char    *n_titles[5] = {
        "N1  WROOM-32UE (2G)",
        "N2  XIAO C5 A-01 (5G)",
        "N3  C5-ZERO OLED (5G)",
        "N4  XIAO C6 A-01 (2G)",
        "N5  XIAO C5 #2 (5G)"
    };
    static const uint32_t n_colors[5] = { C_AMBER, C_SKY, C_GREEN, C_VIOLET, C_TEAL };
    for (int i = 0; i < 5; i++) {
        lv_obj_t *nc = mk_panel(hc, 6, 23 + i * 36, 296, 34, C_CARD, C_BORDER, 5);
        mk_panel(nc, 0, 0, 4, 32, n_colors[i], n_colors[i], 0);
        mk_label(nc, &lv_font_montserrat_10, C_INK, LV_ALIGN_TOP_LEFT, 10, 2, n_titles[i]);
        s_node_state_lbl[i] = mk_label(nc, &lv_font_montserrat_10, C_DIM,
                                       LV_ALIGN_TOP_RIGHT, -8, 2, "WAIT");
        s_node_stats_lbl[i] = mk_label(nc, &lv_font_montserrat_10, C_SUB,
                                       LV_ALIGN_BOTTOM_LEFT, 10, -3, "W:0  B:0  SWP:0  OBS:0");
    }

    lv_obj_t *list = mk_scroll_area(page, 6, 214, 308, PAGE_H - 218);
    s_node_empty = mk_label(list, &lv_font_montserrat_12, C_DIM,
                            LV_ALIGN_CENTER, 0, 16, "waiting for N1 - N5 reports...");
    init_card_pool(list, s_node_cards, CARD_POOL, C_AMBER);
}

static void build_sec_page(lv_obj_t *page)
{
    lv_obj_t *sc = mk_panel(page, 6, 6, 308, 66, C_PANEL, C_BORDER, 8);
    mk_label(sc, &lv_font_montserrat_12, C_GREEN, LV_ALIGN_TOP_LEFT, 8, 4, "SECURITY AUDIT");
    s_sec_threat_pill = mk_pill(sc, "CLEAR", C_GREEN);
    lv_obj_align(s_sec_threat_pill, LV_ALIGN_TOP_RIGHT, -8, 3);
    if (gfx_create(&s_sec_bar_gfx, sc, 296, 16)) {
        lv_obj_set_pos(s_sec_bar_gfx.canvas, 6, 26);
    }
    s_sec_legend = mk_label(sc, &lv_font_montserrat_10, C_SUB,
                            LV_ALIGN_BOTTOM_LEFT, 8, -4, "OPEN:0 WEP:0 WPA2:0 WPA3:0");

    lv_obj_t *vc = mk_panel(page, 6, 78, 198, 92, C_PANEL, C_BORDER, 8);
    mk_label(vc, &lv_font_montserrat_10, C_CYAN, LV_ALIGN_TOP_LEFT, 8, 4, "TOP HARDWARE VENDORS");
    for (int i = 0; i < 5; i++) {
        int y = 20 + i * 14;
        s_ven_name[i] = mk_label(vc, &lv_font_montserrat_10, C_INK,
                                 LV_ALIGN_TOP_LEFT, 8, y, "--");
        lv_label_set_long_mode(s_ven_name[i], LV_LABEL_LONG_MODE_DOTS);
        lv_obj_set_width(s_ven_name[i], 88);

        lv_obj_t *tr = mk_panel(vc, 98, y + 3, 66, 5, 0x13202e, 0x13202e, 1);
        lv_obj_set_style_border_width(tr, 0, 0);
        s_ven_bar[i] = mk_panel(tr, 0, 0, 2, 5, C_CYAN, C_CYAN, 1);
        lv_obj_set_style_border_width(s_ven_bar[i], 0, 0);

        s_ven_cnt[i] = mk_label(vc, &lv_font_montserrat_10, C_SUB,
                                LV_ALIGN_TOP_RIGHT, -8, y, "0");
    }

    lv_obj_t *jbtn = lv_button_create(page);
    lv_obj_set_pos(jbtn, 210, 78);
    lv_obj_set_size(jbtn, 104, 43);
    lv_obj_set_style_bg_color(jbtn, lv_color_hex(C_CARD), 0);
    lv_obj_set_style_border_color(jbtn, lv_color_hex(C_CYAN), 0);
    lv_obj_set_style_border_width(jbtn, 1, 0);
    lv_obj_set_style_radius(jbtn, 6, 0);
    lv_obj_add_event_cb(jbtn, export_json_cb, LV_EVENT_CLICKED, NULL);
    mk_label(jbtn, &lv_font_montserrat_12, C_CYAN, LV_ALIGN_CENTER, 0, 0,
             LV_SYMBOL_SAVE " JSON");

    lv_obj_t *sbtn = lv_button_create(page);
    lv_obj_set_pos(sbtn, 210, 127);
    lv_obj_set_size(sbtn, 104, 43);
    lv_obj_set_style_bg_color(sbtn, lv_color_hex(C_CARD), 0);
    lv_obj_set_style_border_color(sbtn, lv_color_hex(C_GREEN), 0);
    lv_obj_set_style_border_width(sbtn, 1, 0);
    lv_obj_set_style_radius(sbtn, 6, 0);
    lv_obj_add_event_cb(sbtn, snap_btn_cb, LV_EVENT_CLICKED, NULL);
    mk_label(sbtn, &lv_font_montserrat_12, C_GREEN, LV_ALIGN_CENTER, 0, 0,
             LV_SYMBOL_IMAGE " BMP");

    lv_obj_t *list = mk_scroll_area(page, 6, 176, 308, PAGE_H - 180);
    s_sec_empty = mk_label(list, &lv_font_montserrat_12, C_DIM,
                           LV_ALIGN_CENTER, 0, 16, "collecting alerts & notable targets...");
    init_card_pool(list, s_sec_cards, CARD_POOL, C_RED);
}

static void build_hunt_modal(lv_obj_t *scr)
{
    s_hunt_modal = mk_panel(scr, 6, 36, 308, 396, C_BG, C_CYAN, 10);
    lv_obj_set_style_border_width(s_hunt_modal, 2, 0);
    lv_obj_add_flag(s_hunt_modal, LV_OBJ_FLAG_HIDDEN);

    mk_label(s_hunt_modal, &lv_font_montserrat_10, C_RED,
             LV_ALIGN_TOP_LEFT, 10, 8, "FOX-HUNT TARGET LOCK");

    lv_obj_t *xbtn = mk_action_pill(s_hunt_modal, "X CLOSE", C_RED, close_hunt_cb, NULL);
    lv_obj_set_pos(xbtn, 234, 6);
    lv_obj_set_size(xbtn, 64, 24);

    s_hunt_title = mk_label(s_hunt_modal, &lv_font_montserrat_16, C_INK,
                            LV_ALIGN_TOP_LEFT, 10, 26, "--");
    lv_label_set_long_mode(s_hunt_title, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_width(s_hunt_title, 218);

    s_hunt_meta = mk_label(s_hunt_modal, &lv_font_montserrat_10, C_SUB,
                           LV_ALIGN_TOP_LEFT, 10, 48, "--");
    lv_label_set_long_mode(s_hunt_meta, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_width(s_hunt_meta, 286);

    lv_obj_t *rc = mk_panel(s_hunt_modal, 8, 68, 290, 96, C_PANEL, C_BORDER, 8);
    s_hunt_rssi = mk_label(rc, &lv_font_montserrat_28, C_GREEN,
                           LV_ALIGN_TOP_LEFT, 10, 6, "-50 dBm");
    s_hunt_trend = mk_pill(rc, "LOCKED", C_CYAN);
    lv_obj_align(s_hunt_trend, LV_ALIGN_TOP_RIGHT, -10, 10);

    s_hunt_stats = mk_label(rc, &lv_font_montserrat_10, C_SUB,
                            LV_ALIGN_TOP_LEFT, 10, 40, "MIN --  MAX --  SEEN x1");
    if (gfx_create(&s_hunt_geiger_gfx, rc, 276, 26)) {
        lv_obj_set_pos(s_hunt_geiger_gfx.canvas, 6, 62);
    }

    lv_obj_t *sc = mk_panel(s_hunt_modal, 8, 172, 290, 214, C_PANEL, C_BORDER, 8);
    mk_label(sc, &lv_font_montserrat_10, C_CYAN, LV_ALIGN_TOP_LEFT, 8, 5,
             "LIVE 32-SAMPLE RSSI OSCILLOSCOPE");
    mk_label(sc, &lv_font_montserrat_10, C_DIM, LV_ALIGN_TOP_RIGHT, -8, 5, "-30..-98 dBm");
    if (gfx_create(&s_hunt_scope_gfx, sc, 278, 182)) {
        lv_obj_set_pos(s_hunt_scope_gfx.canvas, 6, 24);
    }
}

static void build_gps_modal(lv_obj_t *scr)
{
    s_gps_modal = mk_panel(scr, 6, 36, 308, 396, C_BG, C_CYAN, 10);
    lv_obj_set_style_border_width(s_gps_modal, 2, 0);
    lv_obj_add_flag(s_gps_modal, LV_OBJ_FLAG_HIDDEN);

    mk_label(s_gps_modal, &lv_font_montserrat_12, C_CYAN,
             LV_ALIGN_TOP_LEFT, 10, 8, LV_SYMBOL_GPS " GPS & ANTENNA TUNER");

    s_gps_m_pill = mk_pill(s_gps_modal, "WAIT", C_AMBER);
    lv_obj_set_pos(s_gps_m_pill, 166, 7);

    lv_obj_t *xbtn = mk_action_pill(s_gps_modal, "X", C_RED, close_gps_modal_cb, NULL);
    lv_obj_set_pos(xbtn, 266, 6);
    lv_obj_set_size(xbtn, 32, 22);

    lv_obj_t *ic = mk_panel(s_gps_modal, 8, 34, 290, 92, C_PANEL, C_BORDER, 8);
    s_gps_m_state = mk_label(ic, &lv_font_montserrat_12, C_INK,
                             LV_ALIGN_TOP_LEFT, 8, 6, "SATS: 0 TRK / 0 VIEW");
    s_gps_m_pos = mk_label(ic, &lv_font_montserrat_10, C_SUB,
                           LV_ALIGN_TOP_LEFT, 8, 26, "Waiting for fix...");
    lv_obj_set_width(s_gps_m_pos, 274);
    s_gps_m_uart = mk_label(ic, &lv_font_montserrat_10, C_DIM,
                            LV_ALIGN_BOTTOM_LEFT, 8, -5, "GPIO48 @ 9600");

    lv_obj_t *bc = mk_panel(s_gps_modal, 8, 132, 290, 138, C_PANEL, C_BORDER, 8);
    mk_label(bc, &lv_font_montserrat_10, C_CYAN, LV_ALIGN_TOP_LEFT, 8, 4,
             "LIVE SATELLITE SNR (dB-Hz)");
    mk_label(bc, &lv_font_montserrat_10, C_GREEN, LV_ALIGN_TOP_RIGHT, -8, 4,
             "--- 30dB LOCK");
    if (gfx_create(&s_gps_snr_gfx, bc, 276, 94)) {
        lv_obj_set_pos(s_gps_snr_gfx.canvas, 6, 20);
    }
    s_gps_m_bars_lbl = mk_label(bc, &lv_font_montserrat_10, C_SUB,
                                LV_ALIGN_BOTTOM_LEFT, 6, -4, "--");
    lv_label_set_long_mode(s_gps_m_bars_lbl, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_width(s_gps_m_bars_lbl, 276);

    lv_obj_t *nc = mk_panel(s_gps_modal, 8, 276, 290, 110, C_PANEL, C_BORDER, 8);
    mk_label(nc, &lv_font_montserrat_10, C_AMBER, LV_ALIGN_TOP_LEFT, 8, 4,
             "RAW NMEA STREAM");
    s_gps_m_nmea = mk_label(nc, &lv_font_montserrat_10, C_SUB,
                            LV_ALIGN_TOP_LEFT, 8, 18, "--");
    lv_obj_set_width(s_gps_m_nmea, 274);
}

static void build_lightbar(void)
{
    static const int16_t geo[LB_COUNT][4] = {
        { 0, 0, LCD_H_RES, LIGHTBAR_W },                                   /* top    */
        { 0, LCD_V_RES - LIGHTBAR_W, LCD_H_RES, LIGHTBAR_W },              /* bottom */
        { 0, LIGHTBAR_W, LIGHTBAR_W, LCD_V_RES - 2 * LIGHTBAR_W },         /* left   */
        { LCD_H_RES - LIGHTBAR_W, LIGHTBAR_W, LIGHTBAR_W,
          LCD_V_RES - 2 * LIGHTBAR_W },                                    /* right  */
    };
    for (int i = 0; i < LB_COUNT; i++) {
        lv_obj_t *o = lv_obj_create(lv_layer_top());
        lv_obj_remove_style_all(o);
        lv_obj_set_pos(o, geo[i][0], geo[i][1]);
        lv_obj_set_size(o, geo[i][2], geo[i][3]);
        lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
        lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
        s_lightbar[i] = o;
    }
}

static void lightbar_trigger(lb_mode_t mode)
{
    int64_t now = esp_timer_get_time();
    if (mode == LB_MODE_POLICE) {
        s_lightbar_mode = LB_MODE_POLICE;
        s_lightbar_until_us = now + LIGHTBAR_POLICE_DUR_US;
    } else if (mode == LB_MODE_RAVEN) {
        if (s_lightbar_mode == LB_MODE_POLICE && now < s_lightbar_until_us) {
            return;
        }
        s_lightbar_mode = LB_MODE_RAVEN;
        s_lightbar_until_us = now + LIGHTBAR_POLICE_DUR_US;
    } else if (mode == LB_MODE_ALPR) {
        if ((s_lightbar_mode == LB_MODE_POLICE || s_lightbar_mode == LB_MODE_RAVEN) &&
            now < s_lightbar_until_us) {
            return; /* never downgrade an active police/raven strobe */
        }
        s_lightbar_mode = LB_MODE_ALPR;
        s_lightbar_until_us = now + LIGHTBAR_ALPR_DUR_US;
    }
}

/* Police/Fleet/Axon: top+left red / bottom+right blue, swap, white strobe.
 * Raven gunshot sensor: high-visibility magenta / white / red strobe.
 * ALPR/Flock: alternating amber / red with brief off pulse. */
static void lightbar_cb(lv_timer_t *t)
{
    (void)t;
    if (!s_lightbar[0]) return;
    if (s_lightbar_until_us == 0) return;

    if (esp_timer_get_time() >= s_lightbar_until_us) {
        s_lightbar_until_us = 0;
        s_lightbar_step = 0;
        s_lightbar_mode = LB_MODE_OFF;
        for (int i = 0; i < LB_COUNT; i++) lv_obj_add_flag(s_lightbar[i], LV_OBJ_FLAG_HIDDEN);
        return;
    }

    uint32_t a, b;
    bool off = false;
    if (s_lightbar_mode == LB_MODE_ALPR) {
        static const uint8_t k_alpr_phase[] = { 0, 1, 0, 1, 0, 3, 1, 3 };
        uint8_t ph = k_alpr_phase[s_lightbar_step++ % sizeof(k_alpr_phase)];
        a = C_AMBER;
        b = C_RED;
        if (ph == 1) { a = C_RED; b = C_AMBER; }
        if (ph == 3) { off = true; }
    } else if (s_lightbar_mode == LB_MODE_RAVEN) {
        static const uint8_t k_rav_phase[] = { 0, 1, 2, 3, 0, 1, 2, 3 };
        uint8_t ph = k_rav_phase[s_lightbar_step++ % sizeof(k_rav_phase)];
        a = C_MAGENTA;
        b = C_RED;
        if (ph == 1) { a = C_RED; b = C_MAGENTA; }
        if (ph == 2) { a = C_LB_WHITE; b = C_MAGENTA; }
        if (ph == 3) { off = true; }
    } else {
        static const uint8_t k_phase[] = { 0, 1, 0, 1, 2, 3, 2, 3 }; /* 0=A 1=B 2=white 3=off */
        uint8_t ph = k_phase[s_lightbar_step++ % sizeof(k_phase)];
        a = C_LB_RED;
        b = C_LB_BLUE;
        if (ph == 1) { a = C_LB_BLUE; b = C_LB_RED; }
        if (ph == 2) { a = C_LB_WHITE; b = C_LB_WHITE; }
        if (ph == 3) { off = true; }
    }

    for (int i = 0; i < LB_COUNT; i++) {
        if (off) {
            lv_obj_add_flag(s_lightbar[i], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        bool side_a = (i == LB_TOP || i == LB_LEFT);
        lv_obj_set_style_bg_color(s_lightbar[i], lv_color_hex(side_a ? a : b), 0);
        lv_obj_remove_flag(s_lightbar[i], LV_OBJ_FLAG_HIDDEN);
    }
}

static void build_net_page(lv_obj_t *page)
{
    /* Top card: Ethernet 100M (IP101) */
    lv_obj_t *ec = mk_panel(page, 6, 6, 308, 194, C_PANEL, C_TEAL, 8);
    mk_label(ec, &lv_font_montserrat_12, C_TEAL, LV_ALIGN_TOP_LEFT, 8, 5,
             "ETHERNET 100M (IP101)");
    s_eth_pill = mk_pill(ec, "DOWN", C_DIM);
    lv_obj_align(s_eth_pill, LV_ALIGN_TOP_RIGHT, -8, 4);

    lv_obj_t *b_scan = mk_action_pill(ec, "LAN SCAN", C_TEAL, eth_scan_cb, NULL);
    lv_obj_set_pos(b_scan, 8, 28);
    lv_obj_set_size(b_scan, 92, 24);

    lv_obj_t *b_ping = mk_action_pill(ec, "PING GW", C_CYAN, eth_ping_cb, NULL);
    lv_obj_set_pos(b_ping, 108, 28);
    lv_obj_set_size(b_ping, 92, 24);

    lv_obj_t *b_http = mk_action_pill(ec, "WEB OFF", C_AMBER, eth_http_cb, &s_eth_http_lbl);
    lv_obj_set_pos(b_http, 208, 28);
    lv_obj_set_size(b_http, 92, 24);

    s_eth_info = mk_label(ec, &lv_font_montserrat_10, C_INK,
                          LV_ALIGN_TOP_LEFT, 8, 58, "IP: --   GW: --\nMAC: --   HTTP: OFF");
    lv_obj_set_width(s_eth_info, 292);

    lv_obj_t *hbox = mk_panel(ec, 6, 90, 296, 98, C_BG, C_BORDER, 6);
    lv_obj_add_flag(hbox, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_scroll_dir(hbox, LV_DIR_VER);
    s_eth_hosts = mk_label(hbox, &lv_font_montserrat_10, C_SUB,
                           LV_ALIGN_TOP_LEFT, 6, 4, "Plug RJ45 cable for DHCP, Ping & ARP scan");
    lv_obj_set_width(s_eth_hosts, 282);

    /* Bottom card: USB 2.0 OTG Host */
    lv_obj_t *uc = mk_panel(page, 6, 206, 308, 196, C_PANEL, C_SKY, 8);
    mk_label(uc, &lv_font_montserrat_12, C_SKY, LV_ALIGN_TOP_LEFT, 8, 5,
             "USB 2.0 OTG HOST");
    s_usb_pill = mk_pill(uc, "IDLE", C_DIM);
    lv_obj_align(s_usb_pill, LV_ALIGN_TOP_RIGHT, -8, 4);

    lv_obj_t *b_cyc = mk_action_pill(uc, "CYCLE USB PWR", C_AMBER, usb_cycle_cb, NULL);
    lv_obj_set_pos(b_cyc, 8, 28);
    lv_obj_set_size(b_cyc, 128, 24);

    s_usb_warn = mk_label(uc, &lv_font_montserrat_10, C_GREEN,
                          LV_ALIGN_TOP_RIGHT, -8, 34, "NO HID ALERT");

    s_usb_info = mk_label(uc, &lv_font_montserrat_10, C_INK,
                          LV_ALIGN_TOP_LEFT, 8, 60,
                          "USB-A port ready (HS 480M / FS 12M).\n"
                          "Plug any USB device to inspect:\n"
                          "VID:PID, power (mA), class, strings,\n"
                          "and BadUSB/HID composite check.\n"
                          "Logs saved to /sdcard/usb_log.csv");
    lv_obj_set_width(s_usb_info, 292);
}

static void build_toast(lv_obj_t *scr)
{
    s_toast_box = mk_panel(scr, 40, 34, 240, 28, C_BG, C_GREEN, 6);
    lv_obj_set_style_border_width(s_toast_box, 2, 0);
    s_toast_lbl = mk_label(s_toast_box, &lv_font_montserrat_12, C_GREEN,
                           LV_ALIGN_CENTER, 0, 0, "");
    lv_obj_add_flag(s_toast_box, LV_OBJ_FLAG_HIDDEN);
}

static void build_ui(void)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_color(scr, lv_color_hex(C_BG), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_set_style_text_color(scr, lv_color_hex(C_INK), 0);

    build_top_bar(scr);
    build_bottom_dock(scr);

    for (int i = 0; i < TAB_COUNT; i++) {
        lv_obj_t *p = lv_obj_create(scr);
        lv_obj_remove_flag(p, LV_OBJ_FLAG_SCROLLABLE);
        lv_obj_set_pos(p, 0, HDR_H);
        lv_obj_set_size(p, LCD_H_RES, PAGE_H);
        lv_obj_set_style_bg_color(p, lv_color_hex(C_BG), 0);
        lv_obj_set_style_bg_opa(p, LV_OPA_COVER, 0);
        lv_obj_set_style_border_width(p, 0, 0);
        lv_obj_set_style_pad_all(p, 0, 0);
        s_pages[i] = p;
    }

    build_ops_page(s_pages[0]);
    build_waterfall_page(s_pages[1]);
    build_wifi_page(s_pages[2]);
    build_ble_page(s_pages[3]);
    build_nodes_page(s_pages[4]);
    build_sec_page(s_pages[5]);
    build_net_page(s_pages[6]);

    build_hunt_modal(scr);
    build_gps_modal(scr);
    build_toast(scr);
    build_lightbar();

    select_tab(0);

    lv_timer_create(ui_tick_cb, 400, NULL);
    lv_timer_create(lightbar_cb, LIGHTBAR_STEP_MS, NULL);
}

/* ---------------- live data refresh ---------------- */

static void populate_cards(int filter_mode, bool sort_rssi, dev_card_t *pool, lv_obj_t *empty_lbl)
{
    rf_node_t ds[CARD_POOL];
    size_t n = rf_intel_query(filter_mode, sort_rssi, ds, CARD_POOL);

    if (n == 0) lv_obj_remove_flag(empty_lbl, LV_OBJ_FLAG_HIDDEN);
    else        lv_obj_add_flag(empty_lbl, LV_OBJ_FLAG_HIDDEN);

    char title[WARDRIVE_NAME_LEN];
    char meta[64];
    char rssi_s[16];

    for (int i = 0; i < CARD_POOL; i++) {
        dev_card_t *c = &pool[i];
        if (i >= (int)n) {
            c->valid = false;
            lv_obj_add_flag(c->card, LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        const rf_node_t *d = &ds[i];
        c->valid = true;
        memcpy(c->addr, d->addr, 6);
        c->kind = d->kind;
        lv_obj_remove_flag(c->card, LV_OBJ_FLAG_HIDDEN);

        if (d->name[0]) snprintf(title, sizeof(title), "%s", d->name);
        else snprintf(title, sizeof(title), "%02X:%02X:%02X:%02X:%02X:%02X",
                      d->addr[0], d->addr[1], d->addr[2], d->addr[3], d->addr[4], d->addr[5]);
        lv_label_set_text(c->title, title);

        const char *ven = d->vendor ? d->vendor : "Unknown";
        uint32_t accent = C_CYAN;
        const char *badge = "OK";

        if (d->kind == RF_KIND_WIFI) {
            bool is_5g = (d->channel > 14);
            accent = is_5g ? C_SKY : C_CYAN;
            if (d->surv_kind != SURV_NONE)        { accent = C_RED;   badge = oui_surv_badge((surv_kind_t)d->surv_kind); }
            else if (d->flags & RF_FLAG_EVIL_TWIN)    { accent = C_RED;   badge = "EVIL!"; }
            else if (d->flags & RF_FLAG_WATCHLIST){ accent = C_RED;   badge = "WATCH"; }
            else if (d->auth == 0)               { accent = C_RED;   badge = "OPEN"; }
            else if (d->auth == 1 || d->auth == 2){ accent = C_AMBER; badge = auth_short(d->auth); }
            else if (d->auth == 6 || d->auth == 7 || d->auth == 9) { accent = C_GREEN; badge = auth_short(d->auth); }
            else if (is_5g)                      { badge = "5G"; }
            else                                 { badge = auth_short(d->auth); }

            snprintf(meta, sizeof(meta), "CH%03u | %s | %s | x%lu",
                     (unsigned)d->channel, src_tag(d->source_mask), ven,
                     (unsigned long)d->seen_count);
        } else if (d->kind == RF_KIND_BLE) {
            if (d->surv_kind != SURV_NONE)        { accent = C_RED;     badge = oui_surv_badge((surv_kind_t)d->surv_kind); }
            else if (d->is_matter)                { accent = C_GREEN;   badge = "0xFFF6"; }
            else if (d->flags & RF_FLAG_WATCHLIST){ accent = C_RED;     badge = "WATCH"; }
            else                                  { accent = C_MAGENTA; badge = "BLE"; }

            snprintf(meta, sizeof(meta), "%s | %s | x%lu",
                     src_tag(d->source_mask), ven, (unsigned long)d->seen_count);
        } else {
            accent = (d->flags & RF_FLAG_WATCHLIST) ? C_RED : C_AMBER;
            badge = "15.4";
            snprintf(meta, sizeof(meta), "CH%02u | %02X%02X:%02X%02X | x%lu",
                     (unsigned)d->channel, d->addr[0], d->addr[1],
                     d->addr[2], d->addr[3], (unsigned long)d->seen_count);
        }

        lv_label_set_text(c->meta, meta);
        lv_label_set_text(c->badge, badge);
        lv_obj_set_style_bg_color(c->stripe, lv_color_hex(accent), 0);
        lv_obj_set_style_text_color(c->badge, lv_color_hex(accent), 0);
        lv_obj_set_style_border_color(c->badge, lv_color_hex(accent), 0);

        snprintf(rssi_s, sizeof(rssi_s), "%ddB", (int)d->cur_rssi);
        lv_label_set_text(c->rssi_txt, rssi_s);
        set_signal_bars(c, d->cur_rssi, accent);
    }
}

static void set_pill_state(lv_obj_t *pill, const char *txt, uint32_t col)
{
    lv_label_set_text(pill, txt);
    lv_obj_set_style_text_color(pill, lv_color_hex(col), 0);
    lv_obj_set_style_border_color(pill, lv_color_hex(col), 0);
}

static void ui_tick_cb(lv_timer_t *t)
{
    (void)t;
    s_tick_num++;

    if (s_toast_until_us > 0 && esp_timer_get_time() >= s_toast_until_us) {
        s_toast_until_us = 0;
        lv_obj_add_flag(s_toast_box, LV_OBJ_FLAG_HIDDEN);
    }

    wardrive_stats_t s = wardrive_get_stats();
    rf_summary_t sum;
    rf_bands_t bands;
    int rt = s_req_tab;
    if (rt >= 0 && rt < TAB_COUNT) {
        s_req_tab = -1;
        select_tab(rt);
    }

    rf_intel_get_summary(&sum);
    rf_intel_get_bands(&bands);

    bool c5_ok = c5_link_online();
    uint32_t c6_rx = c6_sdio_rx_frames();
    node_hub_status_t hub;
    node_info_t nodes[5];
    node_fleet_get_hub(&hub);
    node_fleet_get_node(1, &nodes[0]);
    node_fleet_get_node(2, &nodes[1]);
    node_fleet_get_node(3, &nodes[2]);
    node_fleet_get_node(4, &nodes[3]);
    node_fleet_get_node(5, &nodes[4]);
    bool c6_ok = c6_sdio_online();
    uint8_t n_online = node_fleet_online_count();
    char b[112];

    /* Top bar */
    s_rec_blink = !s_rec_blink;
    uint32_t dot_col = s.running ? (s_rec_blink ? C_RED : 0x6b1424) : C_DIM;
    lv_obj_set_style_bg_color(s_hdr_rec_dot, lv_color_hex(dot_col), 0);

    snprintf(b, sizeof(b), "%02lu:%02lu:%02lu",
             (unsigned long)(s.elapsed_s / 3600),
             (unsigned long)((s.elapsed_s / 60) % 60),
             (unsigned long)(s.elapsed_s % 60));
    lv_label_set_text(s_hdr_clock, b);

    bool gps_fix = wardrive_has_fix();
    bool gps_up  = gps_online();
    uint8_t gps_trk  = gps_sats_tracked();
    uint8_t gps_view = gps_sats_in_view();
    uint8_t gps_snr  = gps_max_snr();
    char gps_ant[24];
    gps_antenna_status(gps_ant, sizeof(gps_ant));
    bool gps_ant_err = (strstr(gps_ant, "OPEN") != NULL || strstr(gps_ant, "SHORT") != NULL);

    char gps_pill_txt[16];
    uint32_t gps_col = C_DIM;
    if (gps_ant_err) {
        snprintf(gps_pill_txt, sizeof(gps_pill_txt), "GPS!");
        gps_col = C_RED;
    } else if (gps_fix) {
        snprintf(gps_pill_txt, sizeof(gps_pill_txt), "GPS:%u", (unsigned)gps_trk);
        gps_col = C_GREEN;
    } else if (gps_up) {
        snprintf(gps_pill_txt, sizeof(gps_pill_txt), "G:%uS", (unsigned)gps_view);
        gps_col = (gps_snr >= 28) ? C_CYAN : C_AMBER;
    } else {
        snprintf(gps_pill_txt, sizeof(gps_pill_txt), "GPS");
        gps_col = C_DIM;
    }

    set_pill_state(s_pill_c6, "C6", c6_ok ? C_GREEN : (c6_rx > 0 ? C_AMBER : C_DIM));
    set_pill_state(s_pill_c5, "C5", c5_ok ? C_GREEN : (c5_link_rx_bytes() > 0 ? C_AMBER : C_DIM));
    set_pill_state(s_pill_nrf, "NRF", nrf_link_online() ? C_GREEN : (nrf_link_rx_bytes() > 0 ? C_AMBER : C_DIM));
    set_pill_state(s_pill_n1, "N1", nodes[0].online ? C_GREEN : (nodes[0].ever_seen ? C_AMBER : C_DIM));
    set_pill_state(s_pill_n2, "N2", nodes[1].online ? C_GREEN : (nodes[1].ever_seen ? C_AMBER : C_DIM));
    set_pill_state(s_pill_n3, "N3", nodes[2].online ? C_GREEN : (nodes[2].ever_seen ? C_AMBER : C_DIM));
    set_pill_state(s_pill_n4, "N4", nodes[3].online ? C_GREEN : (nodes[3].ever_seen ? C_AMBER : C_DIM));
    set_pill_state(s_pill_n5, "N5", nodes[4].online ? C_GREEN : (nodes[4].ever_seen ? C_AMBER : C_DIM));
    set_pill_state(s_pill_gps, gps_pill_txt, gps_col);
    set_pill_state(s_pill_sd, "SD", s.sd_error ? C_RED : (sdcard_mounted() ? C_GREEN : C_DIM));

    /* OPS telemetry: LIVE IN-RANGE counts (30 s window) + online node count */
    uint32_t live_w24 = (sum.live_wifi >= sum.live_wifi_5g) ? (sum.live_wifi - sum.live_wifi_5g) : 0;
    uint32_t vals[4] = { live_w24, sum.live_wifi_5g, sum.live_ble, n_online };
    uint32_t vmax = 10;
    for (int i = 0; i < 3; i++) {
        if (vals[i] > vmax) vmax = vals[i];
    }
    for (int i = 0; i < 4; i++) {
        snprintf(b, sizeof(b), "%lu", (unsigned long)vals[i]);
        lv_label_set_text(s_stat_val[i], b);
        uint32_t denom = (i == 3) ? 5U : vmax;
        int bw = (int)((vals[i] * 133U) / denom);
        if (bw > 133) bw = 133;
        if (vals[i] > 0 && bw < 6) bw = 6;
        lv_obj_set_width(s_stat_bar[i], bw);
    }
    snprintf(b, sizeof(b), "TOT:%lu", (unsigned long)sum.live_wifi);
    lv_label_set_text(s_stat_sub_wifi, b);
    uint8_t on_cnt = 0;
    int first_on = -1;
    bool any_seen = false;
    for (int i = 0; i < 5; i++) {
        if (nodes[i].ever_seen) any_seen = true;
        if (nodes[i].online) {
            if (first_on < 0) first_on = i;
            on_cnt++;
        }
    }
    if (on_cnt == 1) {
        snprintf(b, sizeof(b), "N%d %ddB", first_on + 1, (int)nodes[first_on].link_rssi);
        lv_obj_set_style_text_color(s_stat_sub_nodes, lv_color_hex(C_GREEN), 0);
    } else if (on_cnt > 1) {
        snprintf(b, sizeof(b), "%s%s%s%s%s",
                 nodes[0].online ? "N1 " : "",
                 nodes[1].online ? "N2 " : "",
                 nodes[2].online ? "N3 " : "",
                 nodes[3].online ? "N4 " : "",
                 nodes[4].online ? "N5"  : "");
        lv_obj_set_style_text_color(s_stat_sub_nodes, lv_color_hex(C_GREEN), 0);
    } else if (any_seen) {
        snprintf(b, sizeof(b), "STALE");
        lv_obj_set_style_text_color(s_stat_sub_nodes, lv_color_hex(C_AMBER), 0);
    } else {
        snprintf(b, sizeof(b), "WAIT N1-5");
        lv_obj_set_style_text_color(s_stat_sub_nodes, lv_color_hex(C_SUB), 0);
    }
    lv_label_set_text(s_stat_sub_nodes, b);

    uint32_t total_logged = s.wifi_unique + s.ble_unique + s.zigbee_unique;
    snprintf(b, sizeof(b), "LIVE:%lu  LOG:%lu",
             (unsigned long)sum.live_nodes, (unsigned long)total_logged);
    lv_label_set_text(s_act_meta, b);

    if (s_c6_title) {
        lv_label_set_text(s_c6_title, "C6 2.4G");
    }
    if (c6_ok) {
        snprintf(b, sizeof(b), "OK %lu", (unsigned long)c6_rx);
        lv_obj_set_style_text_color(s_c6_sub, lv_color_hex(C_GREEN), 0);
    } else if (c6_rx > 0) {
        snprintf(b, sizeof(b), "WT %lu", (unsigned long)c6_rx);
        lv_obj_set_style_text_color(s_c6_sub, lv_color_hex(C_AMBER), 0);
    } else {
        snprintf(b, sizeof(b), "WAIT");
        lv_obj_set_style_text_color(s_c6_sub, lv_color_hex(C_DIM), 0);
    }
    lv_label_set_text(s_c6_sub, b);

    if (c5_ok) {
        snprintf(b, sizeof(b), "OK %luK", (unsigned long)(c5_link_rx_bytes() / 1024U));
        lv_obj_set_style_text_color(s_c5_sub, lv_color_hex(C_GREEN), 0);
    } else {
        snprintf(b, sizeof(b), "WAIT");
        lv_obj_set_style_text_color(s_c5_sub, lv_color_hex(C_AMBER), 0);
    }
    lv_label_set_text(s_c5_sub, b);

    if (nrf_link_online()) {
        snprintf(b, sizeof(b), "OK %luK", (unsigned long)(nrf_link_rx_bytes() / 1024U));
        lv_obj_set_style_text_color(s_nrf_sub, lv_color_hex(C_GREEN), 0);
    } else {
        snprintf(b, sizeof(b), "WAIT");
        lv_obj_set_style_text_color(s_nrf_sub, lv_color_hex(C_AMBER), 0);
    }
    lv_label_set_text(s_nrf_sub, b);

    if (s_gps_card) {
        lv_obj_set_style_bg_color(s_gps_stripe, lv_color_hex(gps_col), 0);
        lv_obj_set_style_border_color(s_gps_card, lv_color_hex(gps_fix ? C_GREEN : (gps_ant_err ? C_RED : C_BORDER)), 0);
        if (gps_ant_err) {
            lv_label_set_text(s_gps_title, "GPS ANT!");
            lv_label_set_text(s_gps_sub, strstr(gps_ant, "OPEN") ? "OPEN" : "SHORT");
        } else if (gps_fix) {
            snprintf(b, sizeof(b), "FIX %uS", (unsigned)gps_trk);
            lv_label_set_text(s_gps_title, b);
            snprintf(b, sizeof(b), "%udB OK", (unsigned)gps_snr);
            lv_label_set_text(s_gps_sub, b);
        } else if (gps_up) {
            snprintf(b, sizeof(b), "SKY %uS", (unsigned)gps_view);
            lv_label_set_text(s_gps_title, b);
            snprintf(b, sizeof(b), "%udB", (unsigned)gps_snr);
            lv_label_set_text(s_gps_sub, b);
        } else {
            lv_label_set_text(s_gps_title, "GPS OFF");
            lv_label_set_text(s_gps_sub, "NO RX");
        }
        lv_obj_set_style_text_color(s_gps_title, lv_color_hex(gps_col == C_DIM ? C_SUB : gps_col), 0);
        lv_obj_set_style_text_color(s_gps_sub, lv_color_hex(gps_fix ? C_GREEN : (gps_up ? C_INK : C_DIM)), 0);

        int gbw = ((int)(gps_snr > 45 ? 45 : gps_snr) * 62) / 45;
        if (gps_up && gbw < 4) gbw = 4;
        lv_obj_set_width(s_gps_bar, gbw > 0 ? gbw : 2);
        lv_obj_set_style_bg_color(s_gps_bar, lv_color_hex(gps_col), 0);
    }

    /* Surveillance (Flock ALPR / Raven / Axon / Fleet) + GPS POI card & toasts */
    s_last_surv_hit = sum.latest_surv;
    if (sum.surv_alert_seq != s_seen_surv_seq && sum.latest_surv.valid) {
        s_seen_surv_seq = sum.surv_alert_seq;
        char tmsg[64];
        const char *id = sum.latest_surv.name[0] ? sum.latest_surv.name : "MATCH";
        snprintf(tmsg, sizeof(tmsg), "%s %ddB: %s",
                 oui_surv_badge((surv_kind_t)sum.latest_surv.surv_kind),
                 (int)sum.latest_surv.rssi, id);
        show_toast_dur(tmsg, sum.latest_surv.surv_kind == SURV_RAVEN ? C_MAGENTA : C_RED, 4500000LL);
        if (sum.latest_surv.surv_kind == SURV_AXON || sum.latest_surv.surv_kind == SURV_FLEET) {
            lightbar_trigger(LB_MODE_POLICE);
        } else if (sum.latest_surv.surv_kind == SURV_RAVEN) {
            lightbar_trigger(LB_MODE_RAVEN);
        } else {
            lightbar_trigger(LB_MODE_ALPR);
        }
    }
    /* Catch any new Axon/Fleet/Raven/Flock node whose alert was masked by another hit in the same 400ms UI tick. */
    if (sum.axon_cnt > s_last_axon_cnt || sum.fleet_cnt > s_last_fleet_cnt) {
        lightbar_trigger(LB_MODE_POLICE);
    } else if (sum.raven_cnt > s_last_raven_cnt) {
        lightbar_trigger(LB_MODE_RAVEN);
    } else if (sum.flock_cnt > s_last_flock_cnt) {
        lightbar_trigger(LB_MODE_ALPR);
    }
    s_last_axon_cnt  = sum.axon_cnt;
    s_last_fleet_cnt = sum.fleet_cnt;
    s_last_flock_cnt = sum.flock_cnt;
    s_last_raven_cnt = sum.raven_cnt;

    alpr_nearest_t near = {0};
    double plat = 0.0, plon = 0.0;
    bool have_poi = wardrive_get_position(&plat, &plon) &&
                    alpr_db_nearest(plat, plon, &near) && near.dist_m <= 400;
    if (have_poi && near.dist_m <= 250) {
        if (near.poi_idx != s_last_gps_poi_idx) {
            s_last_gps_poi_idx = near.poi_idx;
            char pmsg[64];
            snprintf(pmsg, sizeof(pmsg), "%s %lum %s",
                     alpr_brand_name(near.brand), (unsigned long)near.dist_m, near.cardinal);
            show_toast_dur(pmsg, near.dist_m <= 150 ? C_RED : C_AMBER, 4500000LL);
            if (near.brand == ALPR_BRAND_AXON) {
                lightbar_trigger(LB_MODE_POLICE);
            } else if (near.brand == ALPR_BRAND_RAVEN) {
                lightbar_trigger(LB_MODE_RAVEN);
            } else {
                lightbar_trigger(LB_MODE_ALPR);
            }
            wardrive_log_alert("GPS_ALPR", alpr_brand_name(near.brand), (int)near.dist_m);
        }
    } else if (!have_poi || near.dist_m > 320) {
        s_last_gps_poi_idx = UINT32_MAX;
    }

    /* Refresh 4 big FLOCK / AXON / FLEET / RAVEN counter tiles */
    {
        static const uint32_t s_accts[4] = { C_AMBER, C_RED, C_SKY, C_MAGENTA };
        static const uint8_t  s_kinds[4] = { SURV_FLOCK, SURV_AXON, SURV_FLEET, SURV_RAVEN };
        uint32_t scnts[4] = { sum.flock_cnt, sum.axon_cnt, sum.fleet_cnt, sum.raven_cnt };
        bool rf_live = (sum.latest_surv.valid && sum.latest_surv.age_s <= 45U);
        for (int i = 0; i < 4; i++) {
            snprintf(b, sizeof(b), "%lu", (unsigned long)scnts[i]);
            lv_label_set_text(s_surv_cnt[i], b);
            bool poi_match = have_poi && !rf_live && (
                (i == 0 && (near.brand != ALPR_BRAND_AXON && near.brand != ALPR_BRAND_RAVEN)) ||
                (i == 1 && near.brand == ALPR_BRAND_AXON) ||
                (i == 3 && near.brand == ALPR_BRAND_RAVEN));
            bool active_hit = (rf_live && sum.latest_surv.surv_kind == s_kinds[i]) || poi_match;
            bool lit = active_hit || scnts[i] > 0;
            uint32_t bcol = active_hit ? (s_rec_blink ? C_RED : s_accts[i]) :
                            (scnts[i] > 0 ? s_accts[i] : C_BORDER);
            lv_obj_set_style_border_width(s_surv_box[i], lit ? 2 : 1, 0);
            lv_obj_set_style_border_color(s_surv_box[i], lv_color_hex(bcol), 0);
            lv_obj_set_style_text_color(s_surv_lbl[i], lv_color_hex(s_accts[i]), 0);
            lv_obj_set_style_text_color(s_surv_cnt[i],
                lv_color_hex(active_hit ? C_RED : (scnts[i] > 0 ? C_INK : C_SUB)), 0);
        }
    }

    if (sum.latest_surv.valid && sum.latest_surv.age_s <= 45U) {
        uint32_t col = s_rec_blink ? C_RED : C_AMBER;
        lv_obj_set_style_border_color(s_surv_card, lv_color_hex(col), 0);
        lv_obj_set_style_bg_color(s_surv_stripe, lv_color_hex(col), 0);
        set_pill_state(s_surv_pill, "ALERT!", C_RED);

        snprintf(b, sizeof(b), "%s %ddB",
                 oui_surv_label((surv_kind_t)sum.latest_surv.surv_kind),
                 (int)sum.latest_surv.rssi);
        lv_obj_set_style_text_color(s_surv_head, lv_color_hex(col), 0);
        lv_label_set_text(s_surv_head, b);

        char id[24];
        if (sum.latest_surv.name[0]) {
            snprintf(id, sizeof(id), "%.23s", sum.latest_surv.name);
        } else {
            snprintf(id, sizeof(id), "%02X:%02X:%02X:%02X:%02X:%02X",
                     sum.latest_surv.addr[0], sum.latest_surv.addr[1], sum.latest_surv.addr[2],
                     sum.latest_surv.addr[3], sum.latest_surv.addr[4], sum.latest_surv.addr[5]);
        }
        snprintf(b, sizeof(b), "%s (%lus) - TAP HUNT",
                 id, (unsigned long)sum.latest_surv.age_s);
        lv_obj_set_style_text_color(s_surv_body, lv_color_hex(C_INK), 0);
        lv_label_set_text(s_surv_body, b);
    } else if (have_poi) {
        uint32_t col = near.dist_m <= 150 ? C_RED : C_AMBER;
        lv_obj_set_style_border_color(s_surv_card, lv_color_hex(col), 0);
        lv_obj_set_style_bg_color(s_surv_stripe, lv_color_hex(col), 0);

        snprintf(b, sizeof(b), "%lum %s", (unsigned long)near.dist_m, near.cardinal);
        set_pill_state(s_surv_pill, b, col);

        snprintf(b, sizeof(b), "%s", alpr_brand_name(near.brand));
        lv_obj_set_style_text_color(s_surv_head, lv_color_hex(col), 0);
        lv_label_set_text(s_surv_head, b);

        snprintf(b, sizeof(b), "GPS ALPR | HDG:%s | %lu DB",
                 near.dir_deg <= 360 ? "DIR" : "--",
                 (unsigned long)alpr_db_count());
        lv_obj_set_style_text_color(s_surv_body, lv_color_hex(C_INK), 0);
        lv_label_set_text(s_surv_body, b);
    } else {
        uint32_t total_surv = sum.flock_cnt + sum.axon_cnt + sum.raven_cnt + sum.fleet_cnt;
        uint32_t col = total_surv > 0 ? C_AMBER : C_GREEN;
        lv_obj_set_style_border_color(s_surv_card, lv_color_hex(total_surv > 0 ? C_AMBER : C_BORDER), 0);
        lv_obj_set_style_bg_color(s_surv_stripe, lv_color_hex(col), 0);

        if (total_surv > 0) {
            snprintf(b, sizeof(b), "%lu HITS", (unsigned long)total_surv);
            set_pill_state(s_surv_pill, b, C_AMBER);
            snprintf(b, sizeof(b), "SURVEILLANCE [%lu]", (unsigned long)total_surv);
            lv_obj_set_style_text_color(s_surv_head, lv_color_hex(C_AMBER), 0);
        } else {
            set_pill_state(s_surv_pill, "ALL CLEAR", C_GREEN);
            snprintf(b, sizeof(b), "SURVEILLANCE");
            lv_obj_set_style_text_color(s_surv_head, lv_color_hex(C_INK), 0);
        }
        lv_label_set_text(s_surv_head, b);

        char ant[24];
        gps_antenna_status(ant, sizeof(ant));
        uint8_t max_snr = gps_max_snr();

        char gps_surv[32];
        if (strstr(ant, "OPEN") != NULL) {
            snprintf(gps_surv, sizeof(gps_surv), "GPS ANT OPEN");
        } else if (strstr(ant, "SHORT") != NULL) {
            snprintf(gps_surv, sizeof(gps_surv), "GPS ANT SHORT");
        } else if (gps_fix) {
            snprintf(gps_surv, sizeof(gps_surv), "GPS ARMED (%uS)", (unsigned)gps_sats_tracked());
        } else if (gps_up) {
            snprintf(gps_surv, sizeof(gps_surv), "GPS SKY (%uS %udB)",
                     (unsigned)gps_sats_in_view(), (unsigned)max_snr);
        } else {
            snprintf(gps_surv, sizeof(gps_surv), "WAIT GPS");
        }
        snprintf(b, sizeof(b), "%s | %lu ALPR POIS", gps_surv, (unsigned long)alpr_db_count());
        lv_obj_set_style_text_color(s_surv_body, lv_color_hex(C_SUB), 0);
        lv_label_set_text(s_surv_body, b);
    }

    if (s.running) {
        lv_label_set_text(s_rec_btn_lbl, LV_SYMBOL_STOP " STOP");
        lv_obj_set_style_text_color(s_rec_btn_lbl, lv_color_hex(C_RED), 0);
        lv_obj_set_style_border_color(s_rec_btn, lv_color_hex(C_RED), 0);
    } else {
        lv_label_set_text(s_rec_btn_lbl, LV_SYMBOL_PLAY " REC");
        lv_obj_set_style_text_color(s_rec_btn_lbl, lv_color_hex(C_CYAN), 0);
        lv_obj_set_style_border_color(s_rec_btn, lv_color_hex(C_CYAN), 0);
    }

    char ant[24];
    gps_antenna_status(ant, sizeof(ant));
    uint8_t max_snr = gps_max_snr();

    char gps_sess[24];
    if (strstr(ant, "OPEN") != NULL) {
        snprintf(gps_sess, sizeof(gps_sess), "ANT OPEN");
    } else if (strstr(ant, "SHORT") != NULL) {
        snprintf(gps_sess, sizeof(gps_sess), "ANT SHORT");
    } else if (gps_fix) {
        snprintf(gps_sess, sizeof(gps_sess), "FIX %uSAT", (unsigned)gps_sats_tracked());
    } else if (gps_up) {
        snprintf(gps_sess, sizeof(gps_sess), "SKY %uS %udB",
                 (unsigned)gps_sats_in_view(), (unsigned)max_snr);
    } else {
        snprintf(gps_sess, sizeof(gps_sess), "NO GPS");
    }
    uint32_t free_mb = sdcard_free_mb();
    snprintf(b, sizeof(b), "%s\n" LV_SYMBOL_SD_CARD " %lu.%luGB  %s",
             s.sd_error ? "SD WRITE ERR" : (s.running ? s.file : "recording paused"),
             (unsigned long)(free_mb / 1024),
             (unsigned long)((free_mb % 1024) / 103),
             gps_sess);
    lv_label_set_text(s_sess_lbl, b);

    /* Always keep waterfall scrolling in background, draw live trace if visible */
    step_waterfall_and_trace(&bands, s_active_tab == 1);
    snprintf(b, sizeof(b), "BEST 2.4:%u  5G:%u",
             (unsigned)bands.best_ch_24, (unsigned)bands.best_ch_5g);
    lv_label_set_text(s_wf_advisor, b);

    /* Headers + active tab graphics */
    snprintf(b, sizeof(b), "%lu AP (5G:%lu)",
             (unsigned long)s.wifi_unique, (unsigned long)s.wifi_5g_unique);
    lv_label_set_text(s_wifi_hdr, b);

    snprintf(b, sizeof(b), "%lu DEVS", (unsigned long)s.ble_unique);
    lv_label_set_text(s_ble_hdr, b);

    if (hub.online) {
        snprintf(b, sizeof(b), "5G %u+2G 1", (unsigned)(hub.hub_channel ? hub.hub_channel : WN_ESPNOW_CHANNEL_5G));
        set_pill_state(s_hub_badge, b, C_GREEN);
    } else if (c5_ok) {
        set_pill_state(s_hub_badge, "WAIT HUB", C_AMBER);
    } else {
        set_pill_state(s_hub_badge, "C5 OFFLINE", C_RED);
    }

    for (int i = 0; i < 5; i++) {
        const node_info_t *nd = &nodes[i];
        if (nd->online) {
            snprintf(b, sizeof(b), "ONLINE %ddB", (int)nd->link_rssi);
            lv_obj_set_style_text_color(s_node_state_lbl[i], lv_color_hex(C_GREEN), 0);
        } else if (nd->ever_seen) {
            snprintf(b, sizeof(b), "STALE %lus", (unsigned long)nd->last_seen_age_s);
            lv_obj_set_style_text_color(s_node_state_lbl[i], lv_color_hex(C_AMBER), 0);
        } else {
            snprintf(b, sizeof(b), "WAIT");
            lv_obj_set_style_text_color(s_node_state_lbl[i], lv_color_hex(C_DIM), 0);
        }
        lv_label_set_text(s_node_state_lbl[i], b);

        snprintf(b, sizeof(b), "W:%lu  B:%lu  SWP:%lu  OBS:%lu",
                 (unsigned long)nd->wifi_aps, (unsigned long)nd->ble_devs,
                 (unsigned long)nd->sweeps, (unsigned long)nd->rx_obs);
        lv_label_set_text(s_node_stats_lbl[i], b);
    }

    if (s_hunt_open) {
        refresh_hunt_modal();
        return;
    }
    if (s_gps_open) {
        refresh_gps_modal();
        return;
    }

    if (s_active_tab == 0) {
        rf_node_t cands[48];
        size_t cn = rf_intel_query(RF_FILTER_ALL, true, cands, 48);
        uint32_t now_s = (uint32_t)(esp_timer_get_time() / 1000000LL);
        int picks[3] = { -1, -1, -1 };
        int pick_n = 0;

        /* Pass 1: surveillance hits heard within RF_LIVE_WINDOW_S */
        for (size_t i = 0; i < cn && pick_n < 3; i++) {
            uint32_t age = (now_s >= cands[i].last_s) ? (now_s - cands[i].last_s) : 0;
            if (age > RF_LIVE_WINDOW_S) continue;
            if (cands[i].surv_kind != SURV_NONE) {
                picks[pick_n++] = (int)i;
            }
        }
        /* Pass 2: strongest remaining live nodes */
        for (size_t i = 0; i < cn && pick_n < 3; i++) {
            uint32_t age = (now_s >= cands[i].last_s) ? (now_s - cands[i].last_s) : 0;
            if (age > RF_LIVE_WINDOW_S) continue;
            bool dup = false;
            for (int k = 0; k < pick_n; k++) {
                if (picks[k] == (int)i) { dup = true; break; }
            }
            if (!dup) picks[pick_n++] = (int)i;
        }

        if (pick_n == 0) lv_obj_remove_flag(s_hot_empty, LV_OBJ_FLAG_HIDDEN);
        else             lv_obj_add_flag(s_hot_empty, LV_OBJ_FLAG_HIDDEN);

        for (int k = 0; k < 3; k++) {
            hot_row_t *r = &s_hot_rows[k];
            if (k >= pick_n) {
                r->valid = false;
                lv_obj_add_flag(r->row, LV_OBJ_FLAG_HIDDEN);
                continue;
            }
            const rf_node_t *d = &cands[picks[k]];
            r->valid = true;
            memcpy(r->addr, d->addr, 6);
            r->kind = d->kind;
            lv_obj_remove_flag(r->row, LV_OBJ_FLAG_HIDDEN);

            uint32_t col = C_CYAN;
            const char *bdg = "2.4";
            if (d->surv_kind != SURV_NONE) {
                col = C_RED;
                bdg = oui_surv_badge((surv_kind_t)d->surv_kind);
            } else if (d->kind == RF_KIND_ZIGBEE) {
                col = C_AMBER; bdg = "ZIG";
            } else if (d->is_matter) {
                col = C_GREEN; bdg = "MTR";
            } else if (d->kind == RF_KIND_BLE) {
                col = C_MAGENTA; bdg = "BLE";
            } else if (d->channel > 14) {
                col = C_SKY; bdg = "5G";
            }

            lv_obj_set_style_bg_color(r->stripe, lv_color_hex(col), 0);
            lv_obj_set_style_text_color(r->badge, lv_color_hex(col), 0);
            lv_label_set_text(r->badge, bdg);

            char ttl[WARDRIVE_NAME_LEN];
            if (d->name[0]) snprintf(ttl, sizeof(ttl), "%s", d->name);
            else snprintf(ttl, sizeof(ttl), "%02X:%02X:%02X:%02X:%02X:%02X",
                          d->addr[0], d->addr[1], d->addr[2],
                          d->addr[3], d->addr[4], d->addr[5]);
            lv_label_set_text(r->title, ttl);

            uint32_t age = (now_s >= d->last_s) ? (now_s - d->last_s) : 0;
            snprintf(b, sizeof(b), "%ddB %lus", (int)d->cur_rssi, (unsigned long)age);
            lv_label_set_text(r->meta, b);
        }
    } else if (s_active_tab == 2) {
        draw_wifi_spectrum(&bands);
    } else if (s_active_tab == 3) {
        wardrive_spectrum_t sp;
        wardrive_get_spectrum(&sp);
        draw_ble_proximity(&sp);
    } else if (s_active_tab == 4) {
        /* NODES tab refreshed in list block below */
    } else if (s_active_tab == 5) {
        draw_sec_bar(&sum);
        uint32_t threats = sum.open_cnt + sum.wep_cnt + sum.evil_twin_cnt + sum.watchlist_cnt;
        if (threats > 0) {
            snprintf(b, sizeof(b), "ALERTS:%lu", (unsigned long)threats);
            set_pill_state(s_sec_threat_pill, b, C_RED);
        } else {
            set_pill_state(s_sec_threat_pill, "CLEAR", C_GREEN);
        }
        snprintf(b, sizeof(b), "OPEN:%lu WEP:%lu WPA2:%lu WPA3:%lu EVIL:%lu",
                 (unsigned long)sum.open_cnt, (unsigned long)sum.wep_cnt,
                 (unsigned long)sum.wpa2_cnt, (unsigned long)sum.wpa3_cnt,
                 (unsigned long)sum.evil_twin_cnt);
        lv_label_set_text(s_sec_legend, b);

        uint16_t maxv = sum.top_vendors[0].count ? sum.top_vendors[0].count : 1;
        for (int i = 0; i < 5; i++) {
            if (sum.top_vendors[i].vendor) {
                lv_label_set_text(s_ven_name[i], sum.top_vendors[i].vendor);
                snprintf(b, sizeof(b), "%u", (unsigned)sum.top_vendors[i].count);
                lv_label_set_text(s_ven_cnt[i], b);
                int vw = (int)((uint32_t)sum.top_vendors[i].count * 66U / (uint32_t)maxv);
                if (vw < 4) vw = 4;
                lv_obj_set_width(s_ven_bar[i], vw);
            } else {
                lv_label_set_text(s_ven_name[i], "--");
                lv_label_set_text(s_ven_cnt[i], "0");
                lv_obj_set_width(s_ven_bar[i], 2);
            }
        }
    } else if (s_active_tab == 6) {
        eth_status_t es;
        eth_tools_get_status(&es);
        if (es.has_ip) {
            set_pill_state(s_eth_pill, "DHCP OK", C_GREEN);
        } else if (es.link_up) {
            snprintf(b, sizeof(b), "%uM %s", (unsigned)es.speed_mbps, es.full_duplex ? "FD" : "HD");
            set_pill_state(s_eth_pill, b, C_AMBER);
        } else {
            set_pill_state(s_eth_pill, es.inited ? "DOWN" : "ERR", es.inited ? C_DIM : C_RED);
        }
        lv_label_set_text(s_eth_http_lbl, es.http_running ? "WEB ON" : "WEB OFF");
        lv_obj_set_style_text_color(s_eth_http_lbl,
            lv_color_hex(es.http_running ? C_GREEN : C_AMBER), 0);

        char eth_buf[140];
        snprintf(eth_buf, sizeof(eth_buf),
                 "IP:%s  GW:%s\nMAC:%02X:%02X:%02X:%02X:%02X:%02X  HTTP:%s",
                 es.has_ip ? es.ip : "--",
                 es.has_ip ? es.gw : "--",
                 es.mac[0], es.mac[1], es.mac[2], es.mac[3], es.mac[4], es.mac[5],
                 es.http_running ? ":80 ON" : "OFF");
        lv_label_set_text(s_eth_info, eth_buf);

        char hbuf[768];
        int o = snprintf(hbuf, sizeof(hbuf), "%s%s\n",
                         es.ping_summary[0] ? es.ping_summary : "NO PING",
                         es.scan_running ? "  [SCANNING...]" : "");
        if (es.host_count == 0) {
            snprintf(hbuf + o, sizeof(hbuf) - (size_t)o,
                     es.has_ip ? "Tap LAN SCAN to sweep /24 subnet" :
                                 "Plug RJ45 cable for DHCP, Ping & ARP scan");
        } else {
            for (int i = 0; i < (int)es.host_count && o + 48 < (int)sizeof(hbuf); i++) {
                const uint8_t *ipb = (const uint8_t *)&es.hosts[i].ip_be;
                const uint8_t *m = es.hosts[i].mac;
                o += snprintf(hbuf + o, sizeof(hbuf) - (size_t)o,
                              "%u.%u.%u.%u %02X:%02X:%02X %s\n",
                              ipb[0], ipb[1], ipb[2], ipb[3],
                              m[3], m[4], m[5],
                              es.hosts[i].vendor ? es.hosts[i].vendor : "");
            }
        }
        lv_label_set_text(s_eth_hosts, hbuf);

        usb_status_t us;
        usb_tools_get_status(&us);
        if (!us.host_ready) {
            set_pill_state(s_usb_pill, "ERR", C_RED);
        } else if (us.dev.connected) {
            const char *sp = (us.dev.speed == 2) ? "HS 480M" :
                             (us.dev.speed == 1) ? "FS 12M" : "LS 1.5M";
            set_pill_state(s_usb_pill, us.dev.badusb_warn ? "HID WARN!" : sp,
                           us.dev.badusb_warn ? C_RED : C_GREEN);
        } else {
            set_pill_state(s_usb_pill, "IDLE", C_DIM);
        }

        if (us.dev.connected) {
            lv_label_set_text(s_usb_warn, us.dev.badusb_warn ? "BADUSB/HID CHECK!" : "OK (NON-HID)");
            lv_obj_set_style_text_color(s_usb_warn,
                lv_color_hex(us.dev.badusb_warn ? C_RED : C_GREEN), 0);

            char ubuf[260];
            snprintf(ubuf, sizeof(ubuf),
                     "PROD: %s\nMFR:  %s\nVID:PID %04X:%04X  PWR:%umA  IF:%u\n"
                     "CLASS: %s\nSER: %s\nPLUG EVENTS: %lu",
                     us.dev.product[0] ? us.dev.product : "(none)",
                     us.dev.mfr[0] ? us.dev.mfr : "(none)",
                     (unsigned)us.dev.vid, (unsigned)us.dev.pid,
                     (unsigned)us.dev.max_power_ma, (unsigned)us.dev.num_ifaces,
                     us.dev.cls_label,
                     us.dev.serial[0] ? us.dev.serial : "(none)",
                     (unsigned long)us.plug_events);
            lv_label_set_text(s_usb_info, ubuf);
        } else {
            char wbuf[32];
            snprintf(wbuf, sizeof(wbuf), "PLUGS:%lu", (unsigned long)us.plug_events);
            lv_label_set_text(s_usb_warn, wbuf);
            lv_obj_set_style_text_color(s_usb_warn, lv_color_hex(C_SUB), 0);
            lv_label_set_text(s_usb_info,
                "USB-A port ready (HS 480M / FS 12M).\n"
                "Plug any USB device to inspect:\n"
                "VID:PID, power (mA), class, strings,\n"
                "and BadUSB/HID composite check.\n"
                "Logs saved to /sdcard/usb_log.csv");
        }
    }

    /* Refresh active list every 2nd tick (800 ms) so RSSI/seen counts stay live */
    if ((s_tick_num & 1U) == 0 || t == NULL) {
        if (s_active_tab == 2) {
            populate_cards(RF_FILTER_WIFI, s_wifi_sort_rssi, s_wifi_cards, s_wifi_empty);
        } else if (s_active_tab == 3) {
            populate_cards(RF_FILTER_BLE, s_ble_sort_rssi, s_ble_cards, s_ble_empty);
        } else if (s_active_tab == 4) {
            populate_cards(RF_FILTER_NODES, true, s_node_cards, s_node_empty);
        } else if (s_active_tab == 5) {
            populate_cards(RF_FILTER_NOTABLE, true, s_sec_cards, s_sec_empty);
        }
    }
}

/* ---------------- touch tuning ---------------- */

static void tune_ft6336u(esp_lcd_panel_io_handle_t tio)
{
    static const uint8_t regs[][2] = {
        { 0x80, 12 }, /* TH_GROUP: light tap (driver hardcodes 70, factory 15) */
        { 0x81, 0  }, /* TH_PEAK: match factory */
        { 0x85, 8  }, /* TH_DIFF */
        { 0x86, 0  }, /* CTRL: stay in active mode */
        { 0x88, 10 }, /* PERIODACTIVE: 100 Hz scan */
        { 0x89, 20 }, /* PERIODMONITOR */
    };
    esp_err_t err = ESP_OK;
    for (size_t i = 0; i < sizeof(regs) / sizeof(regs[0]); i++) {
        uint8_t val = regs[i][1];
        err |= esp_lcd_panel_io_tx_param(tio, regs[i][0], &val, 1);
    }

    uint8_t r_th = 0xFF, r_pk = 0xFF, r_df = 0xFF, r_ct = 0xFF, r_pa = 0xFF;
    esp_lcd_panel_io_rx_param(tio, 0x80, &r_th, 1);
    esp_lcd_panel_io_rx_param(tio, 0x81, &r_pk, 1);
    esp_lcd_panel_io_rx_param(tio, 0x85, &r_df, 1);
    esp_lcd_panel_io_rx_param(tio, 0x86, &r_ct, 1);
    esp_lcd_panel_io_rx_param(tio, 0x88, &r_pa, 1);
    ESP_LOGI(TAG, "FT6336U tuned (%s): thgroup=%u thpeak=%u thdiff=%u ctrl=%u period=%u",
             err == ESP_OK ? "OK" : "ERR", r_th, r_pk, r_df, r_ct, r_pa);
}

/* ---------------- bring-up ---------------- */

esp_err_t display_start(void)
{
    /* Backlight on. */
    gpio_config_t bl = { .pin_bit_mask = 1ULL << LCD_PIN_BL, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&bl);
    gpio_set_level(LCD_PIN_BL, LCD_BL_ON_LEVEL);

    /* Shadow framebuffer in PSRAM for instant BMP screenshots. */
    s_fb_shadow = heap_caps_calloc(LCD_H_RES * LCD_V_RES, sizeof(uint16_t),
                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);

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
    /* This module reads correct colours with inversion OFF, and portrait
     * 320x480 is rotated 90 deg from landscape via MADCTL MX=1, MV=0, MY=0. */
    esp_lcd_panel_invert_color(s_panel, false);
    esp_lcd_panel_swap_xy(s_panel, false);
    esp_lcd_panel_mirror(s_panel, true, false);
    esp_lcd_panel_disp_on_off(s_panel, true);

    /* Hardware-reset FT6336U before scanning I2C so 0x38 is awake. */
    gpio_config_t trst = { .pin_bit_mask = 1ULL << TOUCH_PIN_RST, .mode = GPIO_MODE_OUTPUT };
    gpio_config(&trst);
    gpio_set_level(TOUCH_PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(TOUCH_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(300));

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
        tio_cfg.scl_speed_hz = BOARD_I2C_FREQ_HZ;
        if (esp_lcd_new_panel_io_i2c(i2c, &tio_cfg, &tio) == ESP_OK) {
            esp_lcd_touch_config_t tcfg = {
                .x_max = LCD_H_RES,
                .y_max = LCD_V_RES,
                .rst_gpio_num = GPIO_NUM_NC, /* already reset above */
                .int_gpio_num = TOUCH_PIN_INT,
                .flags = { .swap_xy = false, .mirror_x = false, .mirror_y = false },
            };
            if (esp_lcd_touch_new_i2c_ft5x06(tio, &tcfg, &s_touch) != ESP_OK) {
                ESP_LOGW(TAG, "touch init failed; screen stays read-only");
                s_touch = NULL;
            } else {
                tune_ft6336u(tio);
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
        /* Poll the panel well under the 33 ms default so taps feel immediate. */
        lv_timer_t *rt = lv_indev_get_read_timer(indev);
        if (rt) lv_timer_set_period(rt, 12);
    }

    build_ui();
    xTaskCreatePinnedToCore(lvgl_task, "lvgl", 12288, NULL, 4, NULL, 1);

    ESP_LOGI(TAG, "display up (%dx%d), touch %s",
             LCD_H_RES, LCD_V_RES, s_touch ? "ok" : "absent");
    return ESP_OK;
}
