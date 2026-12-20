#include "display.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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

#define TAB_COUNT   6
#define HDR_H       30
#define DOCK_H      42
#define PAGE_H      (LCD_V_RES - HDR_H - DOCK_H)
#define CARD_POOL   WARDRIVE_TAB_FEED_MAX
#define LVGL_BUF_LINES 32

static const uint32_t s_tab_colors[TAB_COUNT] = {
    C_CYAN, C_VIOLET, C_SKY, C_MAGENTA, C_AMBER, C_GREEN
};

static esp_lcd_panel_handle_t  s_panel;
static esp_lcd_touch_handle_t  s_touch;
static lv_display_t           *s_disp;

/* PSRAM 320x480 RGB565 shadow framebuffer for instant .BMP screenshots */
static uint16_t *s_fb_shadow;
static uint32_t  s_snap_seq;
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
static lv_obj_t *s_pill_c6, *s_pill_c5, *s_pill_nrf, *s_pill_gps, *s_pill_sd;

/* Direct RGB565 pixel canvases */
typedef struct {
    lv_obj_t *canvas;
    uint16_t *px;
    int       w;
    int       h;
    uint32_t  stride_bytes;
} gfx_buf_t;

static gfx_buf_t s_radar_gfx;
static gfx_buf_t s_act_gfx;
static gfx_buf_t s_wf_spec_gfx;
static gfx_buf_t s_wf_gfx;
static gfx_buf_t s_wifi_spec_gfx;
static gfx_buf_t s_ble_prox_gfx;
static gfx_buf_t s_zig_spec_gfx;
static gfx_buf_t s_sec_bar_gfx;
static gfx_buf_t s_hunt_geiger_gfx;
static gfx_buf_t s_hunt_scope_gfx;

/* Fast fixed-point sin/cos lookup (scale 1024, 0..359 deg) */
static int16_t s_sin_lut[360];
static int16_t s_cos_lut[360];
static int     s_radar_deg;
static lv_obj_t *s_radar_live;

/* Axon "light bar": four edge strips on the top layer, strobed red/blue/white. */
#define LIGHTBAR_W        10
#define LIGHTBAR_STEP_MS  110
#define LIGHTBAR_DUR_US   8000000LL
#define C_LB_RED          0xff1a1a
#define C_LB_BLUE         0x1a4dff
#define C_LB_WHITE        0xffffff
enum { LB_TOP, LB_BOTTOM, LB_LEFT, LB_RIGHT, LB_COUNT };
static lv_obj_t  *s_lightbar[LB_COUNT];
static int64_t    s_lightbar_until_us;
static uint32_t   s_lightbar_step;
static uint32_t   s_last_axon_cnt;
static bool    s_rec_blink;

/* OPS tab widgets */
static lv_obj_t *s_stat_val[4];
static lv_obj_t *s_stat_bar[4];
static lv_obj_t *s_stat_sub_wifi;
static lv_obj_t *s_act_meta;
static lv_obj_t *s_c6_sub, *s_c5_sub, *s_nrf_sub;
static lv_obj_t *s_surv_card, *s_surv_stripe, *s_surv_pill, *s_surv_body;
static lv_obj_t *s_rec_btn, *s_rec_btn_lbl, *s_sess_lbl;
static uint32_t  s_seen_surv_seq;
static bool      s_seen_gps_poi;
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

static lv_obj_t  *s_ble_hdr, *s_ble_filt_lbl, *s_ble_sort_lbl, *s_ble_empty;
static dev_card_t s_ble_cards[CARD_POOL];
static bool       s_ble_only_matter = false;
static bool       s_ble_sort_rssi   = true;

static lv_obj_t  *s_zig_hdr, *s_zig_sort_lbl, *s_zig_badge, *s_zig_empty;
static dev_card_t s_zig_cards[CARD_POOL];
static bool       s_zig_sort_rssi = true;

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

static uint32_t s_tick_num;

static void ui_tick_cb(lv_timer_t *t);
static void radar_anim_cb(lv_timer_t *t);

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

static void init_trig_lut(void)
{
    const double pi = 3.14159265358979323846;
    for (int d = 0; d < 360; d++) {
        double rad = (double)d * pi / 180.0;
        s_sin_lut[d] = (int16_t)(sin(rad) * 1024.0);
        s_cos_lut[d] = (int16_t)(cos(rad) * 1024.0);
    }
}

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

static void gfx_ring(const gfx_buf_t *g, int cx, int cy, int r, int thick, uint16_t c, uint8_t a)
{
    int r_out2 = r * r;
    int r_in = r - thick;
    int r_in2 = (r_in > 0) ? r_in * r_in : 0;
    for (int dy = -r; dy <= r; dy++) {
        int yy = cy + dy;
        if ((unsigned)yy >= (unsigned)g->h) continue;
        for (int dx = -r; dx <= r; dx++) {
            int d2 = dx * dx + dy * dy;
            if (d2 <= r_out2 && d2 >= r_in2) gfx_px_blend(g, cx + dx, yy, c, a);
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

    FILE *f = fopen(path, "wb");
    if (!f) {
        show_toast("BMP OPEN FAILED", C_RED);
        return;
    }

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
    fclose(f);

    char msg[48];
    snprintf(msg, sizeof(msg), "SAVED %s", fname);
    show_toast(msg, C_GREEN);
    ESP_LOGI(TAG, "saved screenshot %s", path);
}

/* ---------------- custom tactical frame rendering ---------------- */

static void draw_radar_frame(void)
{
    gfx_buf_t *g = &s_radar_gfx;
    if (!g->px) return;

    const int cx = g->w / 2;
    const int cy = g->h / 2;
    const int max_r = (g->w < g->h ? g->w : g->h) / 2 - 4;

    const uint16_t c_bg     = rgb565_hex(0x04070c);
    const uint16_t c_scope  = rgb565_hex(0x07131d);
    const uint16_t c_grid   = rgb565_hex(0x13384a);
    const uint16_t c_bezel  = rgb565_hex(C_CYAN);
    const uint16_t c_beam   = rgb565_hex(C_CYAN);
    const uint16_t c_red    = rgb565_hex(C_RED);
    const uint16_t c_white  = rgb565_hex(0xffffff);

    gfx_clear(g, c_bg);
    gfx_disc(g, cx, cy, max_r, c_scope, 255);

    gfx_ring(g, cx, cy, max_r / 3, 1, c_grid, 220);
    gfx_ring(g, cx, cy, (max_r * 2) / 3, 1, c_grid, 220);
    gfx_ring(g, cx, cy, max_r, 2, c_bezel, 200);
    gfx_hline(g, cx - max_r + 2, cx + max_r - 2, cy, c_grid, 180);
    gfx_vline(g, cx, cy - max_r + 2, cy + max_r - 2, c_grid, 180);

    for (int d = 0; d < 360; d += 30) {
        int x1 = cx + ((max_r - 5) * s_cos_lut[d]) / 1024;
        int y1 = cy + ((max_r - 5) * s_sin_lut[d]) / 1024;
        int x2 = cx + ((max_r - 1) * s_cos_lut[d]) / 1024;
        int y2 = cy + ((max_r - 1) * s_sin_lut[d]) / 1024;
        gfx_line(g, x1, y1, x2, y2, c_bezel, 180);
    }

    for (int off = 44; off >= 1; off--) {
        int deg = (s_radar_deg - off + 360) % 360;
        uint8_t a = (uint8_t)((46 - off) * 3);
        int x2 = cx + ((max_r - 3) * s_cos_lut[deg]) / 1024;
        int y2 = cy + ((max_r - 3) * s_sin_lut[deg]) / 1024;
        gfx_line(g, cx, cy, x2, y2, c_beam, a);
    }
    {
        int x2 = cx + ((max_r - 2) * s_cos_lut[s_radar_deg]) / 1024;
        int y2 = cy + ((max_r - 2) * s_sin_lut[s_radar_deg]) / 1024;
        gfx_line(g, cx, cy, x2, y2, c_white, 220);
    }

    /* Only plot nodes heard within the live window; fade them out as they age
     * (full brightness for 5 s, then linear down to ~25% at the window edge). */
    rf_node_t devs[WARDRIVE_FEED_MAX];
    size_t n = rf_intel_query(RF_FILTER_ALL, true, devs, WARDRIVE_FEED_MAX);
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000000LL);
    for (size_t i = 0; i < n; i++) {
        const rf_node_t *d = &devs[i];
        uint32_t age = (now >= d->last_s) ? (now - d->last_s) : 0;
        if (age > RF_LIVE_WINDOW_S) continue;
        uint8_t fade = (age <= 5U) ? 255
                     : (uint8_t)(255U - ((age - 5U) * 190U) / (RF_LIVE_WINDOW_S - 5U));
        int deg = (int)(((uint32_t)d->addr[4] * 131U + (uint32_t)d->addr[5] * 37U +
                         (uint32_t)d->channel * 17U) % 360U);

        int rssi = d->cur_rssi;
        if (rssi > -30) rssi = -30;
        if (rssi < -95) rssi = -95;
        int rad = 8 + ((-30 - rssi) * (max_r - 14)) / 65;

        int bx = cx + (rad * s_cos_lut[deg]) / 1024;
        int by = cy + (rad * s_sin_lut[deg]) / 1024;

        bool is_alert = (d->flags & (RF_FLAG_EVIL_TWIN | RF_FLAG_WATCHLIST)) != 0;
        uint16_t col;
        if (is_alert)                     col = c_red;
        else if (d->kind == RF_KIND_ZIGBEE) col = rgb565_hex(C_AMBER);
        else if (d->is_matter)            col = rgb565_hex(C_GREEN);
        else if (d->kind == RF_KIND_BLE)  col = rgb565_hex(C_MAGENTA);
        else if (d->channel > 14)         col = rgb565_hex(C_SKY);
        else                              col = rgb565_hex(C_CYAN);

        int lag = (s_radar_deg - deg + 360) % 360;
        if (lag < 45 || is_alert) {
            uint8_t ping_a = is_alert ? 220 : (uint8_t)(220 - lag * 4);
            ping_a = (uint8_t)(((uint32_t)ping_a * fade) / 255U);
            gfx_ring(g, bx, by, 5, 1, is_alert ? c_red : col, ping_a);
        }

        if (d->is_matter) {
            gfx_ring(g, bx, by, 3, 2, col, fade);
        } else if (d->kind == RF_KIND_ZIGBEE) {
            gfx_hline(g, bx - 3, bx + 3, by, col, fade);
            gfx_vline(g, bx, by - 3, by + 3, col, fade);
        } else {
            gfx_disc(g, bx, by, 2, col, fade);
            gfx_px_blend(g, bx, by, c_white, fade);
        }
    }

    gfx_disc(g, cx, cy, 3, c_bezel, 255);
    gfx_px(g, cx, cy, c_white);
    lv_obj_invalidate(g->canvas);
}

static void draw_activity_graph(void)
{
    gfx_buf_t *g = &s_act_gfx;
    if (!g->px) return;

    const uint16_t c_bg   = rgb565_hex(C_PANEL);
    const uint16_t c_grid = rgb565_hex(0x132232);
    const uint16_t c_cyan = rgb565_hex(C_CYAN);
    const uint16_t c_sky  = rgb565_hex(C_SKY);
    const uint16_t c_wht  = rgb565_hex(0xffffff);

    gfx_clear(g, c_bg);

    int w = g->w, h = g->h;
    for (int gy = 1; gy <= 3; gy++) {
        int y = (h * gy) / 4;
        for (int x = 0; x < w; x += 4) gfx_px(g, x, y, c_grid);
    }
    for (int x = 48; x < w; x += 48) {
        for (int y = 0; y < h; y += 4) gfx_px(g, x, y, c_grid);
    }
    gfx_hline(g, 0, w - 1, h - 1, rgb565_hex(C_BORDER), 255);

    uint8_t act[WARDRIVE_ACT_MAX];
    size_t an = wardrive_activity(act, WARDRIVE_ACT_MAX);
    uint8_t amax = 4;
    for (size_t i = 0; i < an; i++) {
        if (act[i] > amax) amax = act[i];
    }

    int pts_x[WARDRIVE_ACT_MAX];
    int pts_y[WARDRIVE_ACT_MAX];
    size_t pad = WARDRIVE_ACT_MAX - an;
    for (int i = 0; i < WARDRIVE_ACT_MAX; i++) {
        uint8_t v = (i < (int)pad) ? 0 : act[i - (int)pad];
        pts_x[i] = (i * (w - 8)) / (WARDRIVE_ACT_MAX - 1) + 4;
        int bar_h = ((int)v * (h - 12)) / (int)amax;
        pts_y[i] = (h - 3) - bar_h;
    }

    for (int i = 0; i < WARDRIVE_ACT_MAX - 1; i++) {
        int x0 = pts_x[i], y0 = pts_y[i];
        int x1 = pts_x[i + 1], y1 = pts_y[i + 1];
        int span = x1 - x0;
        if (span <= 0) span = 1;
        for (int x = x0; x <= x1; x++) {
            int ytop = y0 + ((y1 - y0) * (x - x0)) / span;
            for (int y = ytop; y < h - 1; y++) {
                int dy = y - ytop;
                int total = (h - 1) - ytop;
                if (total <= 0) total = 1;
                uint8_t a = (uint8_t)(120 - (dy * 105) / total);
                gfx_px_blend(g, x, y, c_sky, a);
            }
        }
    }

    for (int i = 0; i < WARDRIVE_ACT_MAX - 1; i++) {
        gfx_line(g, pts_x[i], pts_y[i], pts_x[i + 1], pts_y[i + 1], c_cyan, 255);
        gfx_line(g, pts_x[i], pts_y[i] + 1, pts_x[i + 1], pts_y[i + 1] + 1, c_cyan, 150);
    }

    int lx = pts_x[WARDRIVE_ACT_MAX - 1];
    int ly = pts_y[WARDRIVE_ACT_MAX - 1];
    gfx_disc(g, lx, ly, 4, c_cyan, 110);
    gfx_disc(g, lx, ly, 2, c_wht, 255);

    lv_obj_invalidate(g->canvas);
}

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
    if (id == 0) {
        select_tab(2); /* WIFI */
    } else if (id == 1) {
        s_ble_only_matter = false;
        select_tab(3); /* BLE */
    } else if (id == 2) {
        s_ble_only_matter = true;
        select_tab(3); /* BLE filtered to Matter 0xFFF6 */
    } else {
        select_tab(4); /* ZIG */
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

static void ble_filt_cb(lv_event_t *e)
{
    (void)e;
    s_ble_only_matter = !s_ble_only_matter;
    lv_label_set_text(s_ble_filt_lbl, s_ble_only_matter ? "MTR 0xFFF6" : "ALL BLE");
    ui_tick_cb(NULL);
}

static void ble_sort_cb(lv_event_t *e)
{
    (void)e;
    s_ble_sort_rssi = !s_ble_sort_rssi;
    lv_label_set_text(s_ble_sort_lbl, s_ble_sort_rssi ? "RSSI" : "NEW");
    ui_tick_cb(NULL);
}

static void zig_sort_cb(lv_event_t *e)
{
    (void)e;
    s_zig_sort_rssi = !s_zig_sort_rssi;
    lv_label_set_text(s_zig_sort_lbl, s_zig_sort_rssi ? "RSSI" : "NEW");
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

    snprintf(b, sizeof(b), "%s  %02X:%02X:%02X:%02X:%02X:%02X  CH%u",
             n.vendor ? n.vendor : "Unknown",
             n.addr[0], n.addr[1], n.addr[2], n.addr[3], n.addr[4], n.addr[5],
             (unsigned)n.channel);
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
                           LV_ALIGN_LEFT_MID, 17, 0, "00:00:00");

    lv_obj_t *pills = lv_obj_create(hdr);
    lv_obj_remove_flag(pills, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_size(pills, 203, 24);
    lv_obj_set_pos(pills, 82, 3);
    lv_obj_set_style_bg_opa(pills, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(pills, 0, 0);
    lv_obj_set_style_pad_all(pills, 0, 0);
    lv_obj_set_style_pad_column(pills, 2, 0);
    lv_obj_set_flex_flow(pills, LV_FLEX_FLOW_ROW);
    lv_obj_set_flex_align(pills, LV_FLEX_ALIGN_END, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);

    s_pill_c6  = mk_pill(pills, "C6",  C_DIM);
    s_pill_c5  = mk_pill(pills, "C5",  C_DIM);
    s_pill_nrf = mk_pill(pills, "NRF", C_DIM);
    s_pill_gps = mk_pill(pills, "GPS", C_DIM);
    s_pill_sd  = mk_pill(pills, "SD",  C_DIM);

    lv_obj_t *snap = mk_action_pill(hdr, LV_SYMBOL_IMAGE, C_CYAN, snap_btn_cb, NULL);
    lv_obj_set_pos(snap, 288, 4);
    lv_obj_set_size(snap, 26, 21);
}

static void build_bottom_dock(lv_obj_t *scr)
{
    static const char *icons[TAB_COUNT] = {
        LV_SYMBOL_GPS, LV_SYMBOL_BARS, LV_SYMBOL_WIFI,
        LV_SYMBOL_BLUETOOTH, LV_SYMBOL_CHARGE, LV_SYMBOL_EYE_OPEN
    };
    static const char *names[TAB_COUNT] = { "OPS", "FALL", "WIFI", "BLE", "ZIG", "SEC" };

    lv_obj_t *dock = mk_panel(scr, 0, LCD_V_RES - DOCK_H, LCD_H_RES, DOCK_H,
                              C_DOCK, C_BORDER, 0);
    lv_obj_set_style_border_side(dock, LV_BORDER_SIDE_TOP, 0);

    int bw = LCD_H_RES / TAB_COUNT; /* 53 px x 6 = 318 px */
    for (int i = 0; i < TAB_COUNT; i++) {
        lv_obj_t *btn = lv_button_create(dock);
        lv_obj_set_pos(btn, 1 + i * bw, 1);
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
    lv_obj_t *rcard = mk_panel(page, 6, 6, 172, 172, C_PANEL, C_CYAN, 8);
    if (gfx_create(&s_radar_gfx, rcard, 164, 164)) {
        lv_obj_center(s_radar_gfx.canvas);
    }
    mk_label(rcard, &lv_font_montserrat_10, C_CYAN, LV_ALIGN_TOP_LEFT, 5, 3, "RF RADAR");
    s_radar_live = mk_label(rcard, &lv_font_montserrat_10, C_SUB, LV_ALIGN_TOP_RIGHT, -5, 3, "LIVE 0");

    static const char    *caps[4] = { "WIFI AP", "BLE 5", "MATTER", "ZIGBEE" };
    static const uint32_t cols[4] = { C_CYAN, C_MAGENTA, C_GREEN, C_AMBER };
    for (int i = 0; i < 4; i++) {
        lv_obj_t *sc = mk_panel(page, 184, 6 + i * 44, 130, 40, C_PANEL, C_BORDER, 6);
        lv_obj_add_event_cb(sc, stat_tile_click_cb, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        mk_panel(sc, 0, 0, 4, 38, cols[i], cols[i], 0);
        mk_label(sc, &lv_font_montserrat_10, cols[i], LV_ALIGN_TOP_LEFT, 9, 4, caps[i]);
        if (i == 0) {
            s_stat_sub_wifi = mk_label(sc, &lv_font_montserrat_10, C_SKY,
                                       LV_ALIGN_BOTTOM_LEFT, 9, -6, "5G: 0");
        }
        s_stat_val[i] = mk_label(sc, &lv_font_montserrat_20, C_INK,
                                 LV_ALIGN_RIGHT_MID, -8, -1, "0");

        lv_obj_t *track = mk_panel(sc, 9, 34, 113, 3, 0x13202e, 0x13202e, 1);
        lv_obj_set_style_border_width(track, 0, 0);
        s_stat_bar[i] = mk_panel(track, 0, 0, 4, 3, cols[i], cols[i], 1);
        lv_obj_set_style_border_width(s_stat_bar[i], 0, 0);
    }

    lv_obj_t *ac = mk_panel(page, 6, 182, 308, 74, C_PANEL, C_BORDER, 8);
    mk_label(ac, &lv_font_montserrat_10, C_CYAN, LV_ALIGN_TOP_LEFT, 8, 4, "RF PULSE");
    s_act_meta = mk_label(ac, &lv_font_montserrat_10, C_SUB,
                          LV_ALIGN_TOP_RIGHT, -8, 4, "PPS:0  OBS:0  SWP:0");
    if (gfx_create(&s_act_gfx, ac, 296, 46)) {
        lv_obj_align(s_act_gfx.canvas, LV_ALIGN_BOTTOM_MID, 0, -4);
    }

    s_surv_card = mk_panel(page, 6, 260, 308, 50, C_CARD, C_BORDER, 6);
    lv_obj_add_event_cb(s_surv_card, surv_card_click_cb, LV_EVENT_CLICKED, NULL);
    s_surv_stripe = mk_panel(s_surv_card, 0, 0, 4, 48, C_GREEN, C_GREEN, 0);
    mk_label(s_surv_card, &lv_font_montserrat_10, C_RED, LV_ALIGN_TOP_LEFT, 9, 4,
             "ALPR · AXON · RAVEN");
    s_surv_pill = mk_pill(s_surv_card, "CLEAR", C_GREEN);
    lv_obj_align(s_surv_pill, LV_ALIGN_TOP_RIGHT, -6, 3);
    s_surv_body = mk_label(s_surv_card, &lv_font_montserrat_10, C_SUB,
                           LV_ALIGN_TOP_LEFT, 9, 20, "FLK:0  AXN:0  RVN:0  FLT:0");
    lv_label_set_long_mode(s_surv_body, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_width(s_surv_body, 292);

    lv_obj_t *c6c = mk_panel(page, 6, 314, 100, 36, C_CARD, C_BORDER, 6);
    mk_panel(c6c, 0, 0, 3, 34, C_CYAN, C_CYAN, 0);
    mk_label(c6c, &lv_font_montserrat_10, C_CYAN, LV_ALIGN_TOP_LEFT, 7, 3, "C6 2.4G");
    s_c6_sub = mk_label(c6c, &lv_font_montserrat_10, C_INK,
                        LV_ALIGN_BOTTOM_LEFT, 7, -4, "RX:0");

    lv_obj_t *c5c = mk_panel(page, 110, 314, 100, 36, C_CARD, C_BORDER, 6);
    mk_panel(c5c, 0, 0, 3, 34, C_AMBER, C_AMBER, 0);
    mk_label(c5c, &lv_font_montserrat_10, C_AMBER, LV_ALIGN_TOP_LEFT, 7, 3, "C5 5G+15.4");
    s_c5_sub = mk_label(c5c, &lv_font_montserrat_10, C_AMBER,
                        LV_ALIGN_BOTTOM_LEFT, 7, -4, "WAIT");

    lv_obj_t *nrfc = mk_panel(page, 214, 314, 100, 36, C_CARD, C_BORDER, 6);
    mk_panel(nrfc, 0, 0, 3, 34, C_MAGENTA, C_MAGENTA, 0);
    mk_label(nrfc, &lv_font_montserrat_10, C_MAGENTA, LV_ALIGN_TOP_LEFT, 7, 3, "NRF BLE5");
    s_nrf_sub = mk_label(nrfc, &lv_font_montserrat_10, C_AMBER,
                         LV_ALIGN_BOTTOM_LEFT, 7, -4, "WAIT");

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
    s_sess_lbl = mk_label(scard, &lv_font_montserrat_12, C_INK,
                          LV_ALIGN_TOP_LEFT, 8, 5, "booting...");
    lv_label_set_long_mode(s_sess_lbl, LV_LABEL_LONG_MODE_DOTS);
    lv_obj_set_width(s_sess_lbl, 174);
}

static void build_waterfall_page(lv_obj_t *page)
{
    lv_obj_t *tc = mk_panel(page, 6, 6, 308, 76, C_PANEL, C_BORDER, 8);
    mk_label(tc, &lv_font_montserrat_10, C_VIOLET, LV_ALIGN_TOP_LEFT, 8, 4, "TRI-BAND LIVE");
    s_wf_advisor = mk_label(tc, &lv_font_montserrat_10, C_GREEN,
                            LV_ALIGN_TOP_RIGHT, -8, 4, "BEST 2.4:-- 5G:-- Z:--");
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
             "2.4G CH1-14     |     5G UNII     |     15.4");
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
    lv_obj_t *fb = mk_action_pill(pc, "ALL BLE", C_GREEN, ble_filt_cb, &s_ble_filt_lbl);
    lv_obj_align(fb, LV_ALIGN_TOP_RIGHT, -54, 3);
    lv_obj_set_height(fb, 18);
    lv_obj_t *sb = mk_action_pill(pc, "RSSI", C_MAGENTA, ble_sort_cb, &s_ble_sort_lbl);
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
                           LV_ALIGN_CENTER, 0, 20, "waiting for BLE 5 frames via C5...");
    init_card_pool(list, s_ble_cards, CARD_POOL, C_MAGENTA);
}

static void build_zig_page(lv_obj_t *page)
{
    lv_obj_t *zc = mk_panel(page, 6, 6, 308, 108, C_PANEL, C_BORDER, 8);
    s_zig_hdr = mk_label(zc, &lv_font_montserrat_12, C_AMBER,
                         LV_ALIGN_TOP_LEFT, 8, 4, "802.15.4: 0");
    lv_obj_t *sb = mk_action_pill(zc, "RSSI", C_AMBER, zig_sort_cb, &s_zig_sort_lbl);
    lv_obj_align(sb, LV_ALIGN_TOP_RIGHT, -58, 3);
    lv_obj_set_height(sb, 18);
    s_zig_badge = mk_pill(zc, "NO C5", C_RED);
    lv_obj_align(s_zig_badge, LV_ALIGN_TOP_RIGHT, -6, 3);

    if (gfx_create(&s_zig_spec_gfx, zc, 296, 64)) {
        lv_obj_set_pos(s_zig_spec_gfx.canvas, 6, 26);
    }
    mk_label(zc, &lv_font_montserrat_10, C_DIM, LV_ALIGN_BOTTOM_LEFT, 8, -2,
             "CH 11          15          20          26");

    lv_obj_t *list = mk_scroll_area(page, 6, 120, 308, PAGE_H - 124);
    s_zig_empty = mk_label(list, &lv_font_montserrat_12, C_DIM,
                           LV_ALIGN_CENTER, 0, 20, "scanning 802.15.4 ch 11-26...");
    init_card_pool(list, s_zig_cards, CARD_POOL, C_AMBER);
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

static void lightbar_trigger(void)
{
    s_lightbar_until_us = esp_timer_get_time() + LIGHTBAR_DUR_US;
}

/* Police-style pattern: top+left red / bottom+right blue, swap, white strobe. */
static void lightbar_cb(lv_timer_t *t)
{
    (void)t;
    if (!s_lightbar[0]) return;
    if (s_lightbar_until_us == 0) return;

    if (esp_timer_get_time() >= s_lightbar_until_us) {
        s_lightbar_until_us = 0;
        s_lightbar_step = 0;
        for (int i = 0; i < LB_COUNT; i++) lv_obj_add_flag(s_lightbar[i], LV_OBJ_FLAG_HIDDEN);
        return;
    }

    static const uint8_t k_phase[] = { 0, 1, 0, 1, 2, 3, 2, 3 }; /* 0=A 1=B 2=white 3=off */
    uint8_t ph = k_phase[s_lightbar_step++ % sizeof(k_phase)];
    uint32_t a = C_LB_RED, b = C_LB_BLUE;
    if (ph == 1) { a = C_LB_BLUE; b = C_LB_RED; }
    if (ph == 2) { a = C_LB_WHITE; b = C_LB_WHITE; }

    for (int i = 0; i < LB_COUNT; i++) {
        if (ph == 3) {
            lv_obj_add_flag(s_lightbar[i], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        bool side_a = (i == LB_TOP || i == LB_LEFT);
        lv_obj_set_style_bg_color(s_lightbar[i], lv_color_hex(side_a ? a : b), 0);
        lv_obj_remove_flag(s_lightbar[i], LV_OBJ_FLAG_HIDDEN);
    }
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
    init_trig_lut();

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
    build_zig_page(s_pages[4]);
    build_sec_page(s_pages[5]);

    build_hunt_modal(scr);
    build_toast(scr);
    build_lightbar();

    draw_radar_frame();
    draw_activity_graph();

    select_tab(0);

    lv_timer_create(ui_tick_cb, 400, NULL);
    lv_timer_create(radar_anim_cb, 65, NULL);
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

            snprintf(meta, sizeof(meta), "CH%03u · %s · x%lu",
                     (unsigned)d->channel, ven, (unsigned long)d->seen_count);
        } else if (d->kind == RF_KIND_BLE) {
            if (d->surv_kind != SURV_NONE)        { accent = C_RED;     badge = oui_surv_badge((surv_kind_t)d->surv_kind); }
            else if (d->is_matter)                { accent = C_GREEN;   badge = "0xFFF6"; }
            else if (d->flags & RF_FLAG_WATCHLIST){ accent = C_RED;     badge = "WATCH"; }
            else                                  { accent = C_MAGENTA; badge = "BLE5"; }

            snprintf(meta, sizeof(meta), "%s · %02X:%02X:%02X · x%lu",
                     ven, d->addr[3], d->addr[4], d->addr[5], (unsigned long)d->seen_count);
        } else {
            accent = (d->flags & RF_FLAG_WATCHLIST) ? C_RED : C_AMBER;
            badge = "15.4";
            snprintf(meta, sizeof(meta), "CH%02u · %02X%02X:%02X%02X · x%lu",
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

static void radar_anim_cb(lv_timer_t *t)
{
    (void)t;
    if (s_active_tab != 0 || s_hunt_open) return;
    s_radar_deg = (s_radar_deg + 9) % 360;
    draw_radar_frame();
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
    rf_intel_get_summary(&sum);
    rf_intel_get_bands(&bands);

    if (s_radar_live) {
        char lb[24];
        if (sum.live_nodes > WARDRIVE_FEED_MAX) {
            snprintf(lb, sizeof(lb), "LIVE %lu (TOP%d)", (unsigned long)sum.live_nodes, WARDRIVE_FEED_MAX);
        } else {
            snprintf(lb, sizeof(lb), "LIVE %lu", (unsigned long)sum.live_nodes);
        }
        lv_label_set_text(s_radar_live, lb);
    }

    bool c5_ok = c5_link_online();
    uint32_t c6_rx = c6_sdio_rx_frames();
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
    set_pill_state(s_pill_c6, "C6", c6_rx > 0 ? C_GREEN : C_AMBER);
    set_pill_state(s_pill_c5, "C5", c5_ok ? C_GREEN : (c5_link_rx_bytes() > 0 ? C_AMBER : C_DIM));
    set_pill_state(s_pill_nrf, "NRF", nrf_link_online() ? C_GREEN : (nrf_link_rx_bytes() > 0 ? C_AMBER : C_DIM));
    set_pill_state(s_pill_gps, "GPS", gps_fix ? C_GREEN : (gps_up ? C_AMBER : C_DIM));
    set_pill_state(s_pill_sd, "SD", s.sd_error ? C_RED : (sdcard_mounted() ? C_GREEN : C_DIM));

    /* OPS telemetry */
    uint32_t vals[4] = { s.wifi_unique, s.ble_unique, s.matter_unique, s.zigbee_unique };
    uint32_t vmax = 10;
    for (int i = 0; i < 4; i++) {
        if (vals[i] > vmax) vmax = vals[i];
    }
    for (int i = 0; i < 4; i++) {
        snprintf(b, sizeof(b), "%lu", (unsigned long)vals[i]);
        lv_label_set_text(s_stat_val[i], b);
        int bw = (int)((vals[i] * 113U) / vmax);
        if (vals[i] > 0 && bw < 6) bw = 6;
        lv_obj_set_width(s_stat_bar[i], bw);
    }
    snprintf(b, sizeof(b), "5G: %lu", (unsigned long)s.wifi_5g_unique);
    lv_label_set_text(s_stat_sub_wifi, b);

    snprintf(b, sizeof(b), "PPS:%lu  OBS:%lu  SWP:%lu",
             (unsigned long)sum.pps, (unsigned long)s.observations, (unsigned long)s.wifi_sweeps);
    lv_label_set_text(s_act_meta, b);

    snprintf(b, sizeof(b), "RX:%lu", (unsigned long)c6_rx);
    lv_label_set_text(s_c6_sub, b);

    if (c5_ok) {
        snprintf(b, sizeof(b), "OK %luB", (unsigned long)c5_link_rx_bytes());
        lv_obj_set_style_text_color(s_c5_sub, lv_color_hex(C_GREEN), 0);
    } else {
        snprintf(b, sizeof(b), "WAIT %luB", (unsigned long)c5_link_rx_bytes());
        lv_obj_set_style_text_color(s_c5_sub, lv_color_hex(C_AMBER), 0);
    }
    lv_label_set_text(s_c5_sub, b);

    if (nrf_link_online()) {
        snprintf(b, sizeof(b), "OK %luB", (unsigned long)nrf_link_rx_bytes());
        lv_obj_set_style_text_color(s_nrf_sub, lv_color_hex(C_GREEN), 0);
    } else {
        snprintf(b, sizeof(b), "WAIT %luB", (unsigned long)nrf_link_rx_bytes());
        lv_obj_set_style_text_color(s_nrf_sub, lv_color_hex(C_AMBER), 0);
    }
    lv_label_set_text(s_nrf_sub, b);

    /* Surveillance (Flock ALPR / Raven / Axon / Fleet) + GPS POI card & toasts */
    s_last_surv_hit = sum.latest_surv;
    if (sum.surv_alert_seq != s_seen_surv_seq && sum.latest_surv.valid) {
        s_seen_surv_seq = sum.surv_alert_seq;
        char tmsg[64];
        const char *id = sum.latest_surv.name[0] ? sum.latest_surv.name : "MATCH";
        snprintf(tmsg, sizeof(tmsg), "%s %ddB: %s",
                 oui_surv_badge((surv_kind_t)sum.latest_surv.surv_kind),
                 (int)sum.latest_surv.rssi, id);
        show_toast_dur(tmsg, C_RED, 4500000LL);
        if (sum.latest_surv.surv_kind == SURV_AXON) lightbar_trigger();
    }
    /* Also catch a new Axon node whose alert was masked by another hit in the same tick. */
    if (sum.axon_cnt > s_last_axon_cnt) lightbar_trigger();
    s_last_axon_cnt = sum.axon_cnt;

    alpr_nearest_t near = {0};
    double plat = 0.0, plon = 0.0;
    bool have_poi = wardrive_get_position(&plat, &plon) &&
                    alpr_db_nearest(plat, plon, &near) && near.dist_m <= 400;
    if (have_poi && near.dist_m <= 250) {
        if (!s_seen_gps_poi) {
            s_seen_gps_poi = true;
            char pmsg[64];
            snprintf(pmsg, sizeof(pmsg), "%s %lum %s",
                     alpr_brand_name(near.brand), (unsigned long)near.dist_m, near.cardinal);
            show_toast_dur(pmsg, near.dist_m <= 150 ? C_RED : C_AMBER, 4500000LL);
        }
    } else {
        s_seen_gps_poi = false;
    }

    if (sum.latest_surv.valid && sum.latest_surv.age_s <= 45U) {
        uint32_t col = s_rec_blink ? C_RED : C_AMBER;
        lv_obj_set_style_border_color(s_surv_card, lv_color_hex(col), 0);
        lv_obj_set_style_bg_color(s_surv_stripe, lv_color_hex(col), 0);
        set_pill_state(s_surv_pill, "ALERT!", C_RED);

        char id[24];
        if (sum.latest_surv.name[0]) {
            snprintf(id, sizeof(id), "%.23s", sum.latest_surv.name);
        } else {
            snprintf(id, sizeof(id), "%02X:%02X:%02X:%02X:%02X:%02X",
                     sum.latest_surv.addr[0], sum.latest_surv.addr[1], sum.latest_surv.addr[2],
                     sum.latest_surv.addr[3], sum.latest_surv.addr[4], sum.latest_surv.addr[5]);
        }
        snprintf(b, sizeof(b), "%s %s %ddB (%lus)\nFLK:%lu AXN:%lu RVN:%lu  TAP HUNT",
                 oui_surv_label((surv_kind_t)sum.latest_surv.surv_kind),
                 id, (int)sum.latest_surv.rssi, (unsigned long)sum.latest_surv.age_s,
                 (unsigned long)sum.flock_cnt, (unsigned long)sum.axon_cnt,
                 (unsigned long)sum.raven_cnt);
        lv_obj_set_style_text_color(s_surv_body, lv_color_hex(C_INK), 0);
        lv_label_set_text(s_surv_body, b);
    } else if (have_poi) {
        uint32_t col = near.dist_m <= 150 ? C_RED : C_AMBER;
        lv_obj_set_style_border_color(s_surv_card, lv_color_hex(col), 0);
        lv_obj_set_style_bg_color(s_surv_stripe, lv_color_hex(col), 0);
        snprintf(b, sizeof(b), "%lum %s", (unsigned long)near.dist_m, near.cardinal);
        set_pill_state(s_surv_pill, b, col);
        snprintf(b, sizeof(b), "GPS %s %lum %s (HDG:%s)\nFLK:%lu AXN:%lu RVN:%lu  DB:%lu",
                 alpr_brand_name(near.brand), (unsigned long)near.dist_m, near.cardinal,
                 near.dir_deg <= 360 ? "DIR" : "--",
                 (unsigned long)sum.flock_cnt, (unsigned long)sum.axon_cnt,
                 (unsigned long)sum.raven_cnt, (unsigned long)alpr_db_count());
        lv_obj_set_style_text_color(s_surv_body, lv_color_hex(C_INK), 0);
        lv_label_set_text(s_surv_body, b);
    } else {
        uint32_t total_surv = sum.flock_cnt + sum.axon_cnt + sum.raven_cnt + sum.fleet_cnt;
        uint32_t col = total_surv > 0 ? C_AMBER : C_GREEN;
        lv_obj_set_style_border_color(s_surv_card, lv_color_hex(total_surv > 0 ? C_AMBER : C_BORDER), 0);
        lv_obj_set_style_bg_color(s_surv_stripe, lv_color_hex(col), 0);
        if (total_surv > 0) {
            snprintf(b, sizeof(b), "%lu HIT", (unsigned long)total_surv);
            set_pill_state(s_surv_pill, b, C_AMBER);
        } else {
            set_pill_state(s_surv_pill, "CLEAR", C_GREEN);
        }
        char gps_surv[24];
        if (gps_fix) {
            snprintf(gps_surv, sizeof(gps_surv), "GPS ARMED (%uS)", (unsigned)gps_sats_tracked());
        } else if (gps_up) {
            snprintf(gps_surv, sizeof(gps_surv), "GPS SKY (%uSAT)", (unsigned)gps_sats_in_view());
        } else {
            snprintf(gps_surv, sizeof(gps_surv), "WAIT GPS");
        }
        snprintf(b, sizeof(b), "FLK:%lu  AXN:%lu  RVN:%lu  FLT:%lu\nSD POIS:%lu  %s",
                 (unsigned long)sum.flock_cnt, (unsigned long)sum.axon_cnt,
                 (unsigned long)sum.raven_cnt, (unsigned long)sum.fleet_cnt,
                 (unsigned long)alpr_db_count(), gps_surv);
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

    char gps_sess[20];
    if (gps_fix) {
        snprintf(gps_sess, sizeof(gps_sess), "FIX %uSAT", (unsigned)gps_sats_tracked());
    } else if (gps_up) {
        snprintf(gps_sess, sizeof(gps_sess), "SKY %uSAT", (unsigned)gps_sats_in_view());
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
    snprintf(b, sizeof(b), "BEST 2.4:%u 5G:%u Z:%u",
             (unsigned)bands.best_ch_24, (unsigned)bands.best_ch_5g, (unsigned)bands.best_ch_zig);
    lv_label_set_text(s_wf_advisor, b);

    /* Headers + active tab graphics */
    snprintf(b, sizeof(b), "%lu AP (5G:%lu)",
             (unsigned long)s.wifi_unique, (unsigned long)s.wifi_5g_unique);
    lv_label_set_text(s_wifi_hdr, b);

    snprintf(b, sizeof(b), "%lu DEVS (MTR:%lu)",
             (unsigned long)s.ble_unique, (unsigned long)s.matter_unique);
    lv_label_set_text(s_ble_hdr, b);
    lv_label_set_text(s_ble_filt_lbl, s_ble_only_matter ? "MTR 0xFFF6" : "ALL BLE");

    snprintf(b, sizeof(b), "802.15.4: %lu", (unsigned long)s.zigbee_unique);
    lv_label_set_text(s_zig_hdr, b);
    set_pill_state(s_zig_badge, c5_ok ? "C5 OK" : "NO C5", c5_ok ? C_GREEN : C_RED);

    if (s_hunt_open) {
        refresh_hunt_modal();
        return;
    }

    if (s_active_tab == 0) {
        draw_activity_graph();
    } else if (s_active_tab == 2) {
        draw_wifi_spectrum(&bands);
    } else if (s_active_tab == 3) {
        wardrive_spectrum_t sp;
        wardrive_get_spectrum(&sp);
        draw_ble_proximity(&sp);
    } else if (s_active_tab == 4) {
        draw_zig_spectrum(&bands);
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
    }

    /* Refresh active list every 2nd tick (800 ms) so RSSI/seen counts stay live */
    if ((s_tick_num & 1U) == 0 || t == NULL) {
        if (s_active_tab == 2) {
            populate_cards(RF_FILTER_WIFI, s_wifi_sort_rssi, s_wifi_cards, s_wifi_empty);
        } else if (s_active_tab == 3) {
            populate_cards(s_ble_only_matter ? RF_FILTER_MATTER : RF_FILTER_BLE,
                           s_ble_sort_rssi, s_ble_cards, s_ble_empty);
        } else if (s_active_tab == 4) {
            populate_cards(RF_FILTER_ZIGBEE, s_zig_sort_rssi, s_zig_cards, s_zig_empty);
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
