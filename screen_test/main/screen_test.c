#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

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
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "screen_test";

#define DISP_W           320
#define DISP_H           480
#define TEST_SPI_HZ      (40 * 1000 * 1000)

/* RGB565 colors (little-endian host representation; swapped to BE for ST7796) */
#define RGB565(r, g, b)  ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | (((b) & 0xF8) >> 3)))
#define COL_BLACK        RGB565(0,   0,   0)
#define COL_WHITE        RGB565(255, 255, 255)
#define COL_GRAY         RGB565(96,  96,  96)
#define COL_RED          RGB565(255, 0,   0)
#define COL_GREEN        RGB565(0,   255, 0)
#define COL_BLUE         RGB565(0,   0,   255)
#define COL_CYAN         RGB565(0,   229, 255)
#define COL_MAGENTA      RGB565(255, 43,  214)
#define COL_YELLOW       RGB565(255, 230, 0)
#define COL_AMBER        RGB565(255, 176, 0)
#define COL_BG           RGB565(5,   7,   10)
#define COL_CANVAS       RGB565(8,   16,  24)
#define COL_PANEL        RGB565(18,  26,  36)

/* FT6336U registers */
#define FT_REG_THGROUP         0x80
#define FT_REG_THPEAK          0x81
#define FT_REG_THDIFF          0x85
#define FT_REG_CTRL            0x86
#define FT_REG_PERIODACTIVE    0x88
#define FT_REG_PERIODMONITOR   0x89
#define FT_REG_CHIP_ID         0xA3
#define FT_REG_FIRMID          0xA6
#define FT_REG_VENDOR_ID       0xA8

/* Vertical layout geometry (320x480) */
#define MAIN_X           8
#define MAIN_Y           80
#define MAIN_W           304
#define MAIN_H           340

#define VP_W             220
#define VP_H             160
#define VP_X             50
#define VP_Y             116
#define BUF_PIXELS       (VP_W * VP_H)

#define BTN_MODE_X       8
#define BTN_MODE_Y       428
#define BTN_MODE_W       96
#define BTN_MODE_H       42

#define BTN_CLR_X        112
#define BTN_CLR_Y        428
#define BTN_CLR_W        88
#define BTN_CLR_H        42

#define BTN_TH_X         208
#define BTN_TH_Y         428
#define BTN_TH_W         104
#define BTN_TH_H         42

typedef enum {
    MODE_60FPS = 0,
    MODE_DRAW  = 1,
} app_mode_t;

static esp_lcd_panel_handle_t    s_panel;
static esp_lcd_panel_io_handle_t s_tio;
static esp_lcd_touch_handle_t    s_touch;
static SemaphoreHandle_t         s_tx_done;
static uint16_t                 *s_buf[2];
static int                       s_render_buf;
static bool                      s_tx_busy;
static bool                      s_touch_ok;

static const uint8_t s_th_presets[] = { 8, 12, 16, 24 };
static size_t        s_th_idx = 1; /* default TH_GROUP = 12 */

static int8_t   s_sin[256];
static uint16_t s_pal_be[256];

static inline uint16_t to_be16(uint16_t c)
{
    return (uint16_t)((c >> 8) | (c << 8));
}

static bool IRAM_ATTR on_color_done(esp_lcd_panel_io_handle_t io,
                                    esp_lcd_panel_io_event_data_t *edata,
                                    void *ctx)
{
    (void)io;
    (void)edata;
    (void)ctx;
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_tx_done, &woken);
    if (woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
    return false;
}

static void sync_tx(void)
{
    if (s_tx_busy) {
        xSemaphoreTake(s_tx_done, portMAX_DELAY);
        s_tx_busy = false;
    }
}

static void draw_rect(int x, int y, int w, int h, uint16_t color)
{
    if (w <= 0 || h <= 0) return;
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > DISP_W) w = DISP_W - x;
    if (y + h > DISP_H) h = DISP_H - y;
    if (w <= 0 || h <= 0) return;

    sync_tx();

    uint16_t be = to_be16(color);
    int chunk = BUF_PIXELS / w;
    if (chunk < 1) chunk = 1;

    int fill_px = w * (h < chunk ? h : chunk);
    for (int i = 0; i < fill_px; i++) {
        s_buf[0][i] = be;
    }

    int row = 0;
    while (row < h) {
        int rows = h - row;
        if (rows > chunk) rows = chunk;
        s_tx_busy = true;
        esp_lcd_panel_draw_bitmap(s_panel, x, y + row, x + w, y + row + rows, s_buf[0]);
        sync_tx();
        row += rows;
    }
}

static void draw_border(int x, int y, int w, int h, int t, uint16_t color)
{
    draw_rect(x, y, w, t, color);
    draw_rect(x, y + h - t, w, t, color);
    draw_rect(x, y, t, h, color);
    draw_rect(x + w - t, y, t, h, color);
}

static void fill_screen(uint16_t color)
{
    draw_rect(0, 0, DISP_W, DISP_H, color);
}

/* Compact 5x7 column-major font (LSB = top row, 5 columns per glyph). */
typedef struct {
    char ch;
    uint8_t cols[5];
} glyph5x7_t;

static const glyph5x7_t s_font[] = {
    { ' ', { 0x00, 0x00, 0x00, 0x00, 0x00 } },
    { '0', { 0x3E, 0x51, 0x49, 0x45, 0x3E } },
    { '1', { 0x00, 0x42, 0x7F, 0x40, 0x00 } },
    { '2', { 0x42, 0x61, 0x51, 0x49, 0x46 } },
    { '3', { 0x21, 0x41, 0x45, 0x4B, 0x31 } },
    { '4', { 0x18, 0x14, 0x12, 0x7F, 0x10 } },
    { '5', { 0x27, 0x45, 0x45, 0x45, 0x39 } },
    { '6', { 0x3C, 0x4A, 0x49, 0x49, 0x30 } },
    { '7', { 0x01, 0x71, 0x09, 0x05, 0x03 } },
    { '8', { 0x36, 0x49, 0x49, 0x49, 0x36 } },
    { '9', { 0x06, 0x49, 0x49, 0x29, 0x1E } },
    { 'A', { 0x7E, 0x11, 0x11, 0x11, 0x7E } },
    { 'B', { 0x7F, 0x49, 0x49, 0x49, 0x36 } },
    { 'C', { 0x3E, 0x41, 0x41, 0x41, 0x22 } },
    { 'D', { 0x7F, 0x41, 0x41, 0x22, 0x1C } },
    { 'E', { 0x7F, 0x49, 0x49, 0x49, 0x41 } },
    { 'F', { 0x7F, 0x09, 0x09, 0x09, 0x01 } },
    { 'G', { 0x3E, 0x41, 0x49, 0x49, 0x7A } },
    { 'H', { 0x7F, 0x08, 0x08, 0x08, 0x7F } },
    { 'I', { 0x00, 0x41, 0x7F, 0x41, 0x00 } },
    { 'J', { 0x20, 0x40, 0x41, 0x3F, 0x01 } },
    { 'K', { 0x7F, 0x08, 0x14, 0x22, 0x41 } },
    { 'L', { 0x7F, 0x40, 0x40, 0x40, 0x40 } },
    { 'M', { 0x7F, 0x02, 0x0C, 0x02, 0x7F } },
    { 'N', { 0x7F, 0x04, 0x08, 0x10, 0x7F } },
    { 'O', { 0x3E, 0x41, 0x41, 0x41, 0x3E } },
    { 'P', { 0x7F, 0x09, 0x09, 0x09, 0x06 } },
    { 'Q', { 0x3E, 0x41, 0x51, 0x21, 0x5E } },
    { 'R', { 0x7F, 0x09, 0x19, 0x29, 0x46 } },
    { 'S', { 0x46, 0x49, 0x49, 0x49, 0x31 } },
    { 'T', { 0x01, 0x01, 0x7F, 0x01, 0x01 } },
    { 'U', { 0x3F, 0x40, 0x40, 0x40, 0x3F } },
    { 'V', { 0x1F, 0x20, 0x40, 0x20, 0x1F } },
    { 'W', { 0x3F, 0x40, 0x38, 0x40, 0x3F } },
    { 'X', { 0x63, 0x14, 0x08, 0x14, 0x63 } },
    { 'Y', { 0x07, 0x08, 0x70, 0x08, 0x07 } },
    { 'Z', { 0x61, 0x51, 0x49, 0x45, 0x43 } },
    { ':', { 0x00, 0x36, 0x36, 0x00, 0x00 } },
    { '-', { 0x08, 0x08, 0x08, 0x08, 0x08 } },
    { '/', { 0x20, 0x10, 0x08, 0x04, 0x02 } },
    { '.', { 0x00, 0x60, 0x60, 0x00, 0x00 } },
    { '(', { 0x00, 0x1C, 0x22, 0x41, 0x00 } },
    { ')', { 0x00, 0x41, 0x22, 0x1C, 0x00 } },
    { '[', { 0x00, 0x7F, 0x41, 0x41, 0x00 } },
    { ']', { 0x00, 0x41, 0x41, 0x7F, 0x00 } },
    { '+', { 0x08, 0x08, 0x3E, 0x08, 0x08 } },
    { '_', { 0x40, 0x40, 0x40, 0x40, 0x40 } },
    { '~', { 0x08, 0x04, 0x08, 0x10, 0x08 } },
};

static const uint8_t *find_glyph(char c)
{
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    for (size_t i = 0; i < sizeof(s_font) / sizeof(s_font[0]); i++) {
        if (s_font[i].ch == c) return s_font[i].cols;
    }
    return s_font[0].cols;
}

static void draw_text(int x, int y, const char *s, int scale, uint16_t fg, uint16_t bg)
{
    if (!s || !*s || scale < 1 || scale > 3) return;

    int step = 6 * scale;
    int th = 7 * scale;
    if (x < 0 || y < 0 || y + th > DISP_H || x + step > DISP_W) return;

    int len = (int)strlen(s);
    int max_x_chars = (DISP_W - x) / step;
    int max_buf_chars = BUF_PIXELS / (step * th);
    if (len > max_x_chars) len = max_x_chars;
    if (len > max_buf_chars) len = max_buf_chars;
    if (len <= 0) return;

    int tw = len * step;

    sync_tx();

    uint16_t fg_be = to_be16(fg);
    uint16_t bg_be = to_be16(bg);
    int total_px = tw * th;
    for (int i = 0; i < total_px; i++) {
        s_buf[0][i] = bg_be;
    }

    for (int ci = 0; ci < len; ci++) {
        const uint8_t *cols = find_glyph(s[ci]);
        int cx = ci * step;
        for (int col = 0; col < 5; col++) {
            uint8_t bits = cols[col];
            for (int r = 0; r < 7; r++) {
                if (!(bits & (1 << r))) continue;
                for (int sr = 0; sr < scale; sr++) {
                    int row_off = (r * scale + sr) * tw + cx + col * scale;
                    for (int sc = 0; sc < scale; sc++) {
                        s_buf[0][row_off + sc] = fg_be;
                    }
                }
            }
        }
    }

    s_tx_busy = true;
    esp_lcd_panel_draw_bitmap(s_panel, x, y, x + tw, y + th, s_buf[0]);
    sync_tx();
}

static void init_lut(void)
{
    const float two_pi = 6.28318530718f;
    for (int i = 0; i < 256; i++) {
        float a = two_pi * (float)i / 256.0f;
        s_sin[i] = (int8_t)(sinf(a) * 127.0f);

        uint8_t r = (uint8_t)(127.5f + 127.5f * sinf(a));
        uint8_t g = (uint8_t)(127.5f + 127.5f * sinf(a + two_pi / 3.0f));
        uint8_t b = (uint8_t)(127.5f + 127.5f * sinf(a + 2.0f * two_pi / 3.0f));
        s_pal_be[i] = to_be16(RGB565(r, g, b));
    }
}

static void draw_top_status(const char *left_txt, uint16_t left_col,
                            const char *right_txt, uint16_t right_col)
{
    if (left_txt) {
        draw_rect(10, 28, 160, 14, COL_BG);
        draw_text(10, 28, left_txt, 2, left_col, COL_BG);
    }
    if (right_txt) {
        draw_rect(172, 28, 138, 14, COL_BG);
        draw_text(176, 28, right_txt, 2, right_col, COL_BG);
    }
}

static void draw_th_button(void)
{
    char lbl[16];
    snprintf(lbl, sizeof(lbl), "[TH:%02u]", s_th_presets[s_th_idx]);
    draw_rect(BTN_TH_X, BTN_TH_Y, BTN_TH_W, BTN_TH_H, COL_PANEL);
    draw_border(BTN_TH_X, BTN_TH_Y, BTN_TH_W, BTN_TH_H, 2, COL_CYAN);
    draw_text(BTN_TH_X + 10, BTN_TH_Y + 14, lbl, 2, COL_CYAN, COL_PANEL);
}

static void draw_60fps_stats(float fps, bool has_fps)
{
    char buf[32];
    if (has_fps) {
        snprintf(buf, sizeof(buf), "VP 220X160: %4.1f FPS", fps);
    } else {
        snprintf(buf, sizeof(buf), "VP 220X160: --.- FPS");
    }
    draw_rect(16, 320, 288, 14, COL_BG);
    draw_text(16, 320, buf, 2, COL_GREEN, COL_BG);

    snprintf(buf, sizeof(buf), "TOUCH TH:%02u  400KHZ", s_th_presets[s_th_idx]);
    draw_rect(16, 372, 288, 14, COL_BG);
    draw_text(16, 372, buf, 2, s_touch_ok ? COL_CYAN : COL_AMBER, COL_BG);
}

static void enter_60fps_view(void)
{
    draw_rect(MAIN_X, MAIN_Y, MAIN_W, MAIN_H, COL_BG);
    draw_text(40, 90, "PLASMA + ORB (TOUCH)", 2, COL_CYAN, COL_BG);
    draw_border(VP_X - 2, VP_Y - 2, VP_W + 4, VP_H + 4, 2, COL_CYAN);

    draw_text(16, 294, "SPI 40MHZ  DBL-DMA", 2, COL_WHITE, COL_BG);
    draw_text(16, 346, "FULL 320X480 MAX ~16FPS", 2, COL_GRAY, COL_BG);
    draw_th_button();
    draw_60fps_stats(0.0f, false);
    draw_top_status("60FPS", COL_GREEN, s_touch_ok ? "   READY" : "NO TOUCH",
                    s_touch_ok ? COL_WHITE : COL_AMBER);
}

static void enter_draw_view(void)
{
    draw_rect(MAIN_X, MAIN_Y, MAIN_W, MAIN_H, COL_CANVAS);
    draw_border(MAIN_X, MAIN_Y, MAIN_W, MAIN_H, 2, COL_CYAN);
    draw_text(MAIN_X + 74, MAIN_Y + 162, "TOUCH TO DRAW", 2, COL_GRAY, COL_CANVAS);
    draw_top_status("DRAW MODE", COL_CYAN, s_touch_ok ? "   READY" : "NO TOUCH",
                    s_touch_ok ? COL_WHITE : COL_AMBER);
}

static void draw_chrome(app_mode_t mode)
{
    fill_screen(COL_BG);
    draw_border(0, 0, DISP_W, DISP_H, 2, COL_WHITE);

    draw_text(10, 8, "P4 60FPS + TOUCH", 2, COL_CYAN, COL_BG);
    draw_text(270, 8, "TOP", 2, COL_WHITE, COL_BG);

    static const struct {
        const char *name;
        uint16_t color;
        uint16_t text_fg;
    } swatches[] = {
        { "RED", COL_RED,     COL_WHITE },
        { "GRN", COL_GREEN,   COL_BLACK },
        { "BLU", COL_BLUE,    COL_WHITE },
        { "CYN", COL_CYAN,    COL_BLACK },
        { "MAG", COL_MAGENTA, COL_WHITE },
        { "YEL", COL_YELLOW,  COL_BLACK },
        { "WHT", COL_WHITE,   COL_BLACK },
        { "GRY", COL_GRAY,    COL_WHITE },
    };
    const int sw_x0 = 8;
    const int sw_y = 50;
    const int sw_w = 37;
    const int sw_h = 24;
    const int sw_gap = 1;
    for (int i = 0; i < 8; i++) {
        int sx = sw_x0 + i * (sw_w + sw_gap);
        draw_rect(sx, sw_y, sw_w, sw_h, swatches[i].color);
        draw_text(sx + 10, sw_y + 8, swatches[i].name, 1, swatches[i].text_fg, swatches[i].color);
    }

    draw_rect(BTN_MODE_X, BTN_MODE_Y, BTN_MODE_W, BTN_MODE_H, COL_PANEL);
    draw_border(BTN_MODE_X, BTN_MODE_Y, BTN_MODE_W, BTN_MODE_H, 2, COL_GREEN);
    draw_text(BTN_MODE_X + 12, BTN_MODE_Y + 14, "[MODE]", 2, COL_GREEN, COL_PANEL);

    draw_rect(BTN_CLR_X, BTN_CLR_Y, BTN_CLR_W, BTN_CLR_H, COL_PANEL);
    draw_border(BTN_CLR_X, BTN_CLR_Y, BTN_CLR_W, BTN_CLR_H, 2, COL_MAGENTA);
    draw_text(BTN_CLR_X + 14, BTN_CLR_Y + 14, "[CLR]", 2, COL_MAGENTA, COL_PANEL);

    draw_th_button();

    if (mode == MODE_60FPS) {
        enter_60fps_view();
    } else {
        enter_draw_view();
    }
}

/* Render full 220x160 plasma + orb into s_buf[s_render_buf] while previous frame DMAs. */
static void prepare_plasma_frame(uint32_t frame, int orb_x, int orb_y)
{
    uint16_t *dst = s_buf[s_render_buf];
    const uint16_t orb_core = to_be16(COL_WHITE);
    const uint16_t orb_ring = to_be16(COL_YELLOW);
    const uint8_t t1 = (uint8_t)(frame * 3);
    const uint8_t t2 = (uint8_t)(frame * 5);

    for (int y = 0; y < VP_H; y++) {
        int dy = y - orb_y;
        int dy2 = dy * dy;
        uint8_t v_y = (uint8_t)s_sin[(uint8_t)((y << 1) + t2)];
        uint16_t *row = dst + y * VP_W;

        for (int x = 0; x < VP_W; x++) {
            int dx = x - orb_x;
            int d2 = dx * dx + dy2;
            if (d2 <= 100) {
                row[x] = orb_core;
            } else if (d2 <= 196) {
                row[x] = orb_ring;
            } else {
                uint8_t v_x = (uint8_t)s_sin[(uint8_t)((x << 1) + t1)];
                uint8_t v_d = (uint8_t)s_sin[(uint8_t)(x + y + t1)];
                uint8_t idx = (uint8_t)((v_x + v_y + v_d) >> 1);
                row[x] = s_pal_be[idx];
            }
        }
    }
}

static void submit_plasma_frame(void)
{
    s_tx_busy = true;
    esp_lcd_panel_draw_bitmap(s_panel, VP_X, VP_Y, VP_X + VP_W, VP_Y + VP_H,
                              s_buf[s_render_buf]);
    s_render_buf ^= 1;
}

static void draw_brush_dot(int cx, int cy, uint16_t color)
{
    const int r = 2; /* 5x5 smooth dot */
    int x0 = cx - r;
    int y0 = cy - r;
    int x1 = cx + r;
    int y1 = cy + r;
    if (x0 < MAIN_X + 2) x0 = MAIN_X + 2;
    if (y0 < MAIN_Y + 2) y0 = MAIN_Y + 2;
    if (x1 > MAIN_X + MAIN_W - 3) x1 = MAIN_X + MAIN_W - 3;
    if (y1 > MAIN_Y + MAIN_H - 3) y1 = MAIN_Y + MAIN_H - 3;
    if (x1 >= x0 && y1 >= y0) {
        draw_rect(x0, y0, x1 - x0 + 1, y1 - y0 + 1, color);
    }
}

static void draw_brush_line(int x0, int y0, int x1, int y1, uint16_t color)
{
    int dx = abs(x1 - x0);
    int sx = (x0 < x1) ? 1 : -1;
    int dy = -abs(y1 - y0);
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;

    for (;;) {
        draw_brush_dot(x0, y0, color);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static esp_err_t init_display(void)
{
    s_tx_done = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_tx_done, ESP_ERR_NO_MEM, TAG, "semaphore");

    size_t buf_bytes = BUF_PIXELS * sizeof(uint16_t);
    s_buf[0] = heap_caps_malloc(buf_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    s_buf[1] = heap_caps_malloc(buf_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    ESP_RETURN_ON_FALSE(s_buf[0] && s_buf[1], ESP_ERR_NO_MEM, TAG, "dma buffers");

    gpio_config_t bl = {
        .pin_bit_mask = 1ULL << LCD_PIN_BL,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&bl), TAG, "backlight gpio");
    gpio_set_level(LCD_PIN_BL, LCD_BL_ON_LEVEL);

    spi_bus_config_t buscfg = {
        .sclk_io_num = LCD_PIN_SCK,
        .mosi_io_num = LCD_PIN_MOSI,
        .miso_io_num = LCD_PIN_MISO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = (int)buf_bytes + 64,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(LCD_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO),
                        TAG, "spi bus");

    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_io_spi_config_t io_cfg = {
        .dc_gpio_num = LCD_PIN_DC,
        .cs_gpio_num = LCD_PIN_CS,
        .pclk_hz = TEST_SPI_HZ,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 4,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi(LCD_SPI_HOST, &io_cfg, &io),
                        TAG, "panel io");

    const esp_lcd_panel_io_callbacks_t cbs = {
        .on_color_trans_done = on_color_done,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_register_event_callbacks(io, &cbs, NULL),
                        TAG, "panel io cb");

    esp_lcd_panel_dev_config_t pcfg = {
        .reset_gpio_num = LCD_PIN_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_BGR,
        .bits_per_pixel = 16,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st7796(io, &pcfg, &s_panel), TAG, "st7796");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(s_panel), TAG, "panel reset");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_panel), TAG, "panel init");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_invert_color(s_panel, false), TAG, "panel invert");
    /* Portrait 320x480 rotated 90 deg from verified landscape (MV=0, MX=1, MY=0). */
    ESP_RETURN_ON_ERROR(esp_lcd_panel_swap_xy(s_panel, false), TAG, "panel swap_xy");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_mirror(s_panel, true, false), TAG, "panel mirror");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_panel, true), TAG, "panel disp on");

    ESP_LOGI(TAG, "ST7796S SPI init OK (%dx%d @ %d MHz)",
             DISP_W, DISP_H, TEST_SPI_HZ / 1000000);
    return ESP_OK;
}

static uint8_t ft_read_reg(uint8_t reg)
{
    uint8_t val = 0xFF;
    esp_lcd_panel_io_rx_param(s_tio, reg, &val, 1);
    return val;
}

static esp_err_t ft_write_reg(uint8_t reg, uint8_t val)
{
    return esp_lcd_panel_io_tx_param(s_tio, reg, &val, 1);
}

static void apply_touch_sensitivity(uint8_t th_group)
{
    if (!s_tio) return;

    esp_err_t err = ESP_OK;
    err |= ft_write_reg(FT_REG_THGROUP, th_group);
    err |= ft_write_reg(FT_REG_THPEAK, 0);
    err |= ft_write_reg(FT_REG_THDIFF, 8);
    err |= ft_write_reg(FT_REG_CTRL, 0);
    err |= ft_write_reg(FT_REG_PERIODACTIVE, 10);
    err |= ft_write_reg(FT_REG_PERIODMONITOR, 20);

    uint8_t r_th = ft_read_reg(FT_REG_THGROUP);
    uint8_t r_pk = ft_read_reg(FT_REG_THPEAK);
    uint8_t r_df = ft_read_reg(FT_REG_THDIFF);
    uint8_t r_ct = ft_read_reg(FT_REG_CTRL);
    uint8_t r_pa = ft_read_reg(FT_REG_PERIODACTIVE);

    ESP_LOGI(TAG, "FT6336U tuned (%s): thgroup=%u thpeak=%u thdiff=%u ctrl=%u period=%u",
             err == ESP_OK ? "OK" : "ERR", r_th, r_pk, r_df, r_ct, r_pa);
}

static void init_touch(void)
{
    /* Pulse touch reset explicitly before scanning I2C so FT6336U is awake. */
    gpio_config_t rst = {
        .pin_bit_mask = 1ULL << TOUCH_PIN_RST,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&rst);
    gpio_set_level(TOUCH_PIN_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(20));
    gpio_set_level(TOUCH_PIN_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(300));

    i2c_master_bus_handle_t i2c = NULL;
    i2c_master_bus_config_t i2ccfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = BOARD_I2C_SDA,
        .scl_io_num = BOARD_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&i2ccfg, &i2c) != ESP_OK) {
        ESP_LOGW(TAG, "I2C bus init failed");
        return;
    }

    char found[128] = "";
    size_t fl = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(i2c, addr, 50) == ESP_OK && fl < sizeof(found) - 6) {
            fl += (size_t)snprintf(found + fl, sizeof(found) - fl, "0x%02X ", addr);
        }
    }
    ESP_LOGI(TAG, "I2C scan (SDA=GPIO%d SCL=GPIO%d): %s",
             BOARD_I2C_SDA, BOARD_I2C_SCL, fl ? found : "nothing responded");

    esp_lcd_panel_io_i2c_config_t tio_cfg = ESP_LCD_TOUCH_IO_I2C_FT5x06_CONFIG();
    tio_cfg.scl_speed_hz = 400000;
    if (esp_lcd_new_panel_io_i2c(i2c, &tio_cfg, &s_tio) != ESP_OK) {
        ESP_LOGW(TAG, "touch panel io init failed");
        return;
    }

    ESP_LOGI(TAG, "FT6336U factory: thgroup=%u thpeak=%u thdiff=%u ctrl=%u period=%u chip=0x%02X firm=0x%02X vend=0x%02X",
             ft_read_reg(FT_REG_THGROUP), ft_read_reg(FT_REG_THPEAK),
             ft_read_reg(FT_REG_THDIFF), ft_read_reg(FT_REG_CTRL),
             ft_read_reg(FT_REG_PERIODACTIVE), ft_read_reg(FT_REG_CHIP_ID),
             ft_read_reg(FT_REG_FIRMID), ft_read_reg(FT_REG_VENDOR_ID));

    esp_lcd_touch_config_t tcfg = {
        .x_max = DISP_W,
        .y_max = DISP_H,
        .rst_gpio_num = GPIO_NUM_NC,
        .int_gpio_num = TOUCH_PIN_INT,
        .flags = { .swap_xy = false, .mirror_x = false, .mirror_y = false },
    };
    if (esp_lcd_touch_new_i2c_ft5x06(s_tio, &tcfg, &s_touch) == ESP_OK) {
        s_touch_ok = true;
        ESP_LOGI(TAG, "FT6336U touch init OK (0x%02X)", TOUCH_I2C_ADDR);
        apply_touch_sensitivity(s_th_presets[s_th_idx]);
    } else {
        s_touch = NULL;
        ESP_LOGW(TAG, "FT6336U touch init failed; screen remains in display-only mode");
    }
}

static bool hit_rect(uint16_t x, uint16_t y, int rx, int ry, int rw, int rh)
{
    return (int)x >= rx && (int)x < (rx + rw) && (int)y >= ry && (int)y < (ry + rh);
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32-P4 60FPS + high-sensitivity touch screen test starting");

    init_lut();
    ESP_ERROR_CHECK(init_display());

    /* Quick startup RGB check. */
    fill_screen(COL_RED);   vTaskDelay(pdMS_TO_TICKS(150));
    fill_screen(COL_GREEN); vTaskDelay(pdMS_TO_TICKS(150));
    fill_screen(COL_BLUE);  vTaskDelay(pdMS_TO_TICKS(150));

    init_touch();

    app_mode_t mode = MODE_60FPS;
    draw_chrome(mode);
    ESP_LOGI(TAG, "60FPS dashboard drawn");

    int orb_x = VP_W / 2;
    int orb_y = VP_H / 2;
    int orb_vx = 3;
    int orb_vy = 2;

    uint32_t frame_total = 0;
    uint32_t fps_frames = 0;
    float    last_fps = 0.0f;
    int64_t  fps_t0_us = esp_timer_get_time();
    int64_t  last_hb_us = fps_t0_us;
    int64_t  last_coord_us = 0;
    int64_t  last_log_us = 0;

    bool     was_pressed = false;
    bool     has_prev_draw = false;
    uint16_t prev_x = 0, prev_y = 0;
    uint16_t last_x = 0, last_y = 0;

    for (;;) {
        if (mode == MODE_60FPS) {
            if (!was_pressed) {
                orb_x += orb_vx;
                orb_y += orb_vy;
                if (orb_x <= 15) { orb_x = 15; orb_vx = abs(orb_vx); }
                if (orb_x >= VP_W - 16) { orb_x = VP_W - 16; orb_vx = -abs(orb_vx); }
                if (orb_y <= 15) { orb_y = 15; orb_vy = abs(orb_vy); }
                if (orb_y >= VP_H - 16) { orb_y = VP_H - 16; orb_vy = -abs(orb_vy); }
            }
            /* Compute next frame while previous frame transmits over SPI DMA. */
            prepare_plasma_frame(frame_total++, orb_x, orb_y);
        }

        /* Wait until SPI bus is 100% quiet before touching the shared I2C lines. */
        sync_tx();
        int64_t now_us = esp_timer_get_time();

        /* Touch polling in SPI-quiet window */
        bool pressed = false;
        uint16_t tx = 0, ty = 0;
        if (s_touch) {
            esp_lcd_touch_point_data_t pt = {0};
            uint8_t count = 0;
            if (esp_lcd_touch_read_data(s_touch) == ESP_OK &&
                esp_lcd_touch_get_data(s_touch, &pt, &count, 1) == ESP_OK && count > 0) {
                pressed = true;
                tx = pt.x;
                ty = pt.y;
                last_x = tx;
                last_y = ty;
            }
        }

        if (pressed) {
            if (now_us - last_log_us >= 150000) {
                last_log_us = now_us;
                ESP_LOGI(TAG, "touch: x=%u y=%u", tx, ty);
            }
            if (now_us - last_coord_us >= 60000) {
                last_coord_us = now_us;
                char cbuf[16];
                snprintf(cbuf, sizeof(cbuf), "X:%03u Y:%03u", tx, ty);
                draw_top_status(NULL, 0, cbuf, COL_YELLOW);
            }

            if (mode == MODE_60FPS) {
                if (hit_rect(tx, ty, VP_X - 20, VP_Y - 20, VP_W + 40, VP_H + 40)) {
                    int target_x = (int)tx - VP_X;
                    int target_y = (int)ty - VP_Y;
                    if (target_x < 16) target_x = 16;
                    if (target_x > VP_W - 17) target_x = VP_W - 17;
                    if (target_y < 16) target_y = 16;
                    if (target_y > VP_H - 17) target_y = VP_H - 17;
                    orb_x += (target_x - orb_x) / 3;
                    orb_y += (target_y - orb_y) / 3;
                }
            } else {
                if (hit_rect(tx, ty, MAIN_X + 2, MAIN_Y + 2, MAIN_W - 4, MAIN_H - 4)) {
                    if (has_prev_draw) {
                        draw_brush_line(prev_x, prev_y, tx, ty, COL_YELLOW);
                    } else {
                        draw_brush_dot(tx, ty, COL_YELLOW);
                    }
                    prev_x = tx;
                    prev_y = ty;
                    has_prev_draw = true;
                } else {
                    has_prev_draw = false;
                }
            }
            was_pressed = true;
        } else if (was_pressed) {
            was_pressed = false;
            has_prev_draw = false;
            draw_top_status(NULL, 0, "   READY", COL_WHITE);

            if (hit_rect(last_x, last_y, BTN_MODE_X, BTN_MODE_Y, BTN_MODE_W, BTN_MODE_H)) {
                mode = (mode == MODE_60FPS) ? MODE_DRAW : MODE_60FPS;
                ESP_LOGI(TAG, "button: MODE -> %s", mode == MODE_60FPS ? "60FPS" : "DRAW");
                if (mode == MODE_60FPS) {
                    fps_frames = 0;
                    fps_t0_us = esp_timer_get_time();
                    enter_60fps_view();
                    prepare_plasma_frame(frame_total++, orb_x, orb_y);
                } else {
                    enter_draw_view();
                }
            } else if (hit_rect(last_x, last_y, BTN_CLR_X, BTN_CLR_Y, BTN_CLR_W, BTN_CLR_H)) {
                ESP_LOGI(TAG, "button: CLR");
                if (mode == MODE_DRAW) {
                    enter_draw_view();
                } else {
                    orb_vx = (orb_vx >= 0) ? -5 : 5;
                    orb_vy = (orb_vy >= 0) ? -4 : 4;
                }
            } else if (hit_rect(last_x, last_y, BTN_TH_X, BTN_TH_Y, BTN_TH_W, BTN_TH_H)) {
                s_th_idx = (s_th_idx + 1) % (sizeof(s_th_presets) / sizeof(s_th_presets[0]));
                apply_touch_sensitivity(s_th_presets[s_th_idx]);
                draw_th_button();
                if (mode == MODE_60FPS) {
                    draw_60fps_stats(last_fps, last_fps > 0.1f);
                }
            }
        }

        if (mode == MODE_60FPS) {
            now_us = esp_timer_get_time();
            int64_t dt_us = now_us - fps_t0_us;
            if (dt_us >= 500000) {
                last_fps = (float)fps_frames * 1000000.0f / (float)dt_us;
                fps_frames = 0;
                fps_t0_us = now_us;

                char fbuf[16];
                snprintf(fbuf, sizeof(fbuf), "%4.1f FPS", last_fps);
                draw_top_status(fbuf, COL_GREEN, NULL, 0);
                draw_60fps_stats(last_fps, true);
            }
            submit_plasma_frame();
            fps_frames++;
        } else {
            vTaskDelay(1);
            now_us = esp_timer_get_time();
        }

        if (now_us - last_hb_us >= 2000000) {
            last_hb_us = now_us;
            ESP_LOGI(TAG, "mode=%s fps=%.1f th=%u touch=%s",
                     mode == MODE_60FPS ? "60FPS" : "DRAW",
                     last_fps,
                     s_th_presets[s_th_idx],
                     s_touch_ok ? "ok" : "absent");
        }
    }
}
