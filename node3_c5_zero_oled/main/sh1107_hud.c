/*
 * sh1107_hud.c — Pure-C SH1107 128x128 I2C OLED HUD driver for Node 3
 * (Waveshare ESP32-C5-Zero).
 *
 * Uses open-drain bit-banged I2C with internal pull-ups, 9-clock bus recovery,
 * automatic SDA/SCL pair probe (GPIO4/GPIO5 then swapped), 0x3C/0x3D probe,
 * dirty-page flushing, and runtime 90-degree rotation (default rot=2, 180 deg).
 */

#include "sh1107_hud.h"

#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

static const char *TAG = "sh1107";

#define OLED_W      128
#define OLED_H      128
#define OLED_PAGES  (OLED_H / 8)

static uint8_t s_def_sda;
static uint8_t s_def_scl;
static uint8_t s_sda;
static uint8_t s_scl;
static uint8_t s_addr = 0x3C;
static uint8_t s_rot = 2;
static bool    s_avail = false;
static int64_t s_last_probe_us;

static uint8_t s_fb[OLED_W * OLED_PAGES];
static uint8_t s_sent[OLED_W * OLED_PAGES];

/* Init sequence matching verified esp32c5-waveshare-zero/esp32c5_eyes driver. */
static const uint8_t kSh1107InitSeq[] = {
    0xAE,        /* Display OFF */
    0xDC, 0x00,  /* Start line = 0 */
    0x81, 0x78,  /* Contrast */
    0x20,        /* Page addressing mode */
    0xA1,        /* Segment remap */
    0xC8,        /* COM output scan direction decremented */
    0xA8, 0x7F,  /* Multiplex ratio = 128 */
    0xD3, 0x00,  /* Display offset = 0 */
    0xD5, 0xF0,  /* Clock divide/oscillator (~115 Hz scan) */
    0xD9, 0x22,  /* Pre-charge period */
    0xDB, 0x35,  /* VCOMH deselect level */
    0xDA, 0x12,  /* COM pins hardware config */
    0xAD, 0x8B,  /* DC-DC converter ON */
    0xA4,        /* Resume from RAM */
    0xA6,        /* Normal display */
    0xAF         /* Display ON */
};

/* Compact 5x7 ASCII font covering 0x20 (' ') .. 0x5F ('_'). */
static const uint8_t kFont5x7[64][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /*   */
    {0x00,0x00,0x5F,0x00,0x00}, /* ! */
    {0x00,0x07,0x00,0x07,0x00}, /* " */
    {0x14,0x7F,0x14,0x7F,0x14}, /* # */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* $ */
    {0x23,0x13,0x08,0x64,0x62}, /* % */
    {0x36,0x49,0x55,0x22,0x50}, /* & */
    {0x00,0x05,0x03,0x00,0x00}, /* ' */
    {0x00,0x1C,0x22,0x41,0x00}, /* ( */
    {0x00,0x41,0x22,0x1C,0x00}, /* ) */
    {0x14,0x08,0x3E,0x08,0x14}, /* * */
    {0x08,0x08,0x3E,0x08,0x08}, /* + */
    {0x00,0x50,0x30,0x00,0x00}, /* , */
    {0x08,0x08,0x08,0x08,0x08}, /* - */
    {0x00,0x60,0x60,0x00,0x00}, /* . */
    {0x20,0x10,0x08,0x04,0x02}, /* / */
    {0x3E,0x51,0x49,0x45,0x3E}, /* 0 */
    {0x00,0x42,0x7F,0x40,0x00}, /* 1 */
    {0x42,0x61,0x51,0x49,0x46}, /* 2 */
    {0x21,0x41,0x45,0x4B,0x31}, /* 3 */
    {0x18,0x14,0x12,0x7F,0x10}, /* 4 */
    {0x27,0x45,0x45,0x45,0x39}, /* 5 */
    {0x3C,0x4A,0x49,0x49,0x30}, /* 6 */
    {0x01,0x71,0x09,0x05,0x03}, /* 7 */
    {0x36,0x49,0x49,0x49,0x36}, /* 8 */
    {0x06,0x49,0x49,0x29,0x1E}, /* 9 */
    {0x00,0x36,0x36,0x00,0x00}, /* : */
    {0x00,0x56,0x36,0x00,0x00}, /* ; */
    {0x08,0x14,0x22,0x41,0x00}, /* < */
    {0x14,0x14,0x14,0x14,0x14}, /* = */
    {0x00,0x41,0x22,0x14,0x08}, /* > */
    {0x02,0x01,0x51,0x09,0x06}, /* ? */
    {0x32,0x49,0x79,0x41,0x3E}, /* @ */
    {0x7E,0x11,0x11,0x11,0x7E}, /* A */
    {0x7F,0x49,0x49,0x49,0x36}, /* B */
    {0x3E,0x41,0x41,0x41,0x22}, /* C */
    {0x7F,0x41,0x41,0x22,0x1C}, /* D */
    {0x7F,0x49,0x49,0x49,0x41}, /* E */
    {0x7F,0x09,0x09,0x09,0x01}, /* F */
    {0x3E,0x41,0x49,0x49,0x7A}, /* G */
    {0x7F,0x08,0x08,0x08,0x7F}, /* H */
    {0x00,0x41,0x7F,0x41,0x00}, /* I */
    {0x20,0x40,0x41,0x3F,0x01}, /* J */
    {0x7F,0x08,0x14,0x22,0x41}, /* K */
    {0x7F,0x40,0x40,0x40,0x40}, /* L */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* M */
    {0x7F,0x04,0x08,0x10,0x7F}, /* N */
    {0x3E,0x41,0x41,0x41,0x3E}, /* O */
    {0x7F,0x09,0x09,0x09,0x06}, /* P */
    {0x3E,0x41,0x51,0x21,0x5E}, /* Q */
    {0x7F,0x09,0x19,0x29,0x46}, /* R */
    {0x46,0x49,0x49,0x49,0x31}, /* S */
    {0x01,0x01,0x7F,0x01,0x01}, /* T */
    {0x3F,0x40,0x40,0x40,0x3F}, /* U */
    {0x1F,0x20,0x40,0x20,0x1F}, /* V */
    {0x3F,0x40,0x38,0x40,0x3F}, /* W */
    {0x63,0x14,0x08,0x14,0x63}, /* X */
    {0x07,0x08,0x70,0x08,0x07}, /* Y */
    {0x61,0x51,0x49,0x45,0x43}, /* Z */
    {0x00,0x7F,0x41,0x41,0x00}, /* [ */
    {0x02,0x04,0x08,0x10,0x20}, /* \ */
    {0x00,0x41,0x41,0x7F,0x00}, /* ] */
    {0x04,0x02,0x01,0x02,0x04}, /* ^ */
    {0x40,0x40,0x40,0x40,0x40}, /* _ */
};

/* ---- Open-drain software I2C helpers ------------------------------------ */

static void cfg_od_pin(uint8_t pin)
{
    gpio_config_t c = {
        .pin_bit_mask = 1ULL << pin,
        .mode         = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&c);
    gpio_set_level((gpio_num_t)pin, 1);
}

static bool raise_scl(uint8_t scl)
{
    gpio_set_level((gpio_num_t)scl, 1);
    int64_t t0 = esp_timer_get_time();
    while (!gpio_get_level((gpio_num_t)scl)) {
        if ((esp_timer_get_time() - t0) >= 1000) return false;
    }
    esp_rom_delay_us(1);
    return true;
}

static void bus_stop(uint8_t sda, uint8_t scl)
{
    gpio_set_level((gpio_num_t)scl, 0);
    gpio_set_level((gpio_num_t)sda, 0);
    esp_rom_delay_us(1);
    (void)raise_scl(scl);
    gpio_set_level((gpio_num_t)sda, 1);
    esp_rom_delay_us(1);
}

static bool recover_bus(uint8_t sda, uint8_t scl)
{
    cfg_od_pin(sda);
    cfg_od_pin(scl);
    esp_rom_delay_us(5);
    if (!raise_scl(scl)) return false;
    for (int i = 0; i < 9 && !gpio_get_level((gpio_num_t)sda); i++) {
        gpio_set_level((gpio_num_t)scl, 0);
        esp_rom_delay_us(4);
        if (!raise_scl(scl)) return false;
    }
    bus_stop(sda, scl);
    return gpio_get_level((gpio_num_t)sda) && gpio_get_level((gpio_num_t)scl);
}

static bool sw_start(uint8_t sda, uint8_t scl)
{
    gpio_set_level((gpio_num_t)sda, 1);
    if (!raise_scl(scl)) return false;
    gpio_set_level((gpio_num_t)sda, 0);
    esp_rom_delay_us(1);
    return true;
}

static bool sw_write_byte(uint8_t sda, uint8_t scl, uint8_t byte)
{
    for (int bit = 7; bit >= 0; bit--) {
        gpio_set_level((gpio_num_t)scl, 0);
        gpio_set_level((gpio_num_t)sda, (byte >> bit) & 1);
        esp_rom_delay_us(1);
        if (!raise_scl(scl)) return false;
    }
    gpio_set_level((gpio_num_t)scl, 0);
    gpio_set_level((gpio_num_t)sda, 1);
    esp_rom_delay_us(1);
    bool ack = raise_scl(scl) && !gpio_get_level((gpio_num_t)sda);
    gpio_set_level((gpio_num_t)scl, 0);
    return ack;
}

static bool sw_probe_addr(uint8_t sda, uint8_t scl, uint8_t addr)
{
    if (!sw_start(sda, scl)) {
        bus_stop(sda, scl);
        return false;
    }
    bool ack = sw_write_byte(sda, scl, (uint8_t)(addr << 1));
    bus_stop(sda, scl);
    return ack;
}

static bool sw_write_packet(uint8_t ctrl, const uint8_t *data, size_t len)
{
    if (!sw_start(s_sda, s_scl)) {
        bus_stop(s_sda, s_scl);
        return false;
    }
    if (!sw_write_byte(s_sda, s_scl, (uint8_t)(s_addr << 1)) ||
        !sw_write_byte(s_sda, s_scl, ctrl)) {
        bus_stop(s_sda, s_scl);
        return false;
    }
    for (size_t i = 0; i < len; i++) {
        if (!sw_write_byte(s_sda, s_scl, data[i])) {
            bus_stop(s_sda, s_scl);
            return false;
        }
    }
    bus_stop(s_sda, s_scl);
    return true;
}

static bool send_page(uint8_t page, const uint8_t *pdata)
{
    uint8_t cmd[3] = { (uint8_t)(0xB0U | (page & 0x0FU)), 0x00, 0x10 };
    if (!sw_write_packet(0x00, cmd, sizeof(cmd))) return false;
    if (!sw_write_packet(0x40, pdata, 64)) return false;
    if (!sw_write_packet(0x40, pdata + 64, 64)) return false;
    return true;
}

static bool probe_pair(uint8_t sda, uint8_t scl)
{
    if (!recover_bus(sda, scl)) return false;
    const uint8_t addrs[2] = { 0x3C, 0x3D };
    for (int i = 0; i < 2; i++) {
        if (sw_probe_addr(sda, scl, addrs[i])) {
            s_sda  = sda;
            s_scl  = scl;
            s_addr = addrs[i];
            return true;
        }
    }
    return false;
}

static bool init_panel(void)
{
    if (!sw_write_packet(0x00, kSh1107InitSeq, sizeof(kSh1107InitSeq))) {
        return false;
    }
    memset(s_sent, 0xFF, sizeof(s_sent));
    return true;
}

static bool try_bring_up(void)
{
    s_last_probe_us = esp_timer_get_time();
    s_avail = false;

    bool found = probe_pair(s_def_sda, s_def_scl);
    if (!found) {
        found = probe_pair(s_def_scl, s_def_sda);
    }
    if (!found) {
        ESP_LOGW(TAG, "SH1107 not found on GPIO%u/%u (0x3C/0x3D)",
                 (unsigned)s_def_sda, (unsigned)s_def_scl);
        return false;
    }
    if (!init_panel()) {
        ESP_LOGW(TAG, "SH1107 init failed at 0x%02X", (unsigned)s_addr);
        return false;
    }
    s_avail = true;
    ESP_LOGI(TAG, "SH1107 128x128 ready at 0x%02X (SDA=GPIO%u SCL=GPIO%u rot=%u)",
             (unsigned)s_addr, (unsigned)s_sda, (unsigned)s_scl, (unsigned)s_rot);
    return true;
}

/* ---- Framebuffer raster helpers ----------------------------------------- */

static void fb_clear(void)
{
    memset(s_fb, 0, sizeof(s_fb));
}

static void fb_px(int x, int y, bool on)
{
    if (x < 0 || x >= OLED_W || y < 0 || y >= OLED_H) return;
    int rx = x, ry = y;
    switch (s_rot & 3U) {
    case 1: rx = OLED_W - 1 - y; ry = x; break;
    case 2: rx = OLED_W - 1 - x; ry = OLED_H - 1 - y; break;
    case 3: rx = y; ry = OLED_H - 1 - x; break;
    default: break;
    }
    uint8_t mask = (uint8_t)(1U << (ry & 7));
    uint8_t *cell = &s_fb[(ry >> 3) * OLED_W + rx];
    if (on) *cell |= mask;
    else    *cell &= (uint8_t)~mask;
}

static void fb_fill_rect(int x, int y, int w, int h, bool on)
{
    for (int py = y; py < y + h; py++) {
        for (int px = x; px < x + w; px++) {
            fb_px(px, py, on);
        }
    }
}

static void fb_rect(int x, int y, int w, int h, bool on)
{
    for (int px = x; px < x + w; px++) {
        fb_px(px, y, on);
        fb_px(px, y + h - 1, on);
    }
    for (int py = y; py < y + h; py++) {
        fb_px(x, py, on);
        fb_px(x + w - 1, py, on);
    }
}

static void fb_char(int x, int y, char c, bool on)
{
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (c < 0x20 || c > 0x5F) c = ' ';
    const uint8_t *glyph = kFont5x7[(int)c - 0x20];
    for (int col = 0; col < 5; col++) {
        uint8_t bits = glyph[col];
        for (int row = 0; row < 7; row++) {
            if (bits & (1U << row)) {
                fb_px(x + col, y + row, on);
            }
        }
    }
}

static void fb_str(int x, int y, const char *s, bool on, int max_chars)
{
    int cx = x;
    for (int i = 0; s && s[i] && i < max_chars; i++) {
        fb_char(cx, y, s[i], on);
        cx += 6;
    }
}

static bool fb_flush(void)
{
    if (!s_avail) {
        if ((esp_timer_get_time() - s_last_probe_us) < 4000000LL) return false;
        if (!try_bring_up()) return false;
    }
    for (uint8_t page = 0; page < OLED_PAGES; page++) {
        int base = page * OLED_W;
        if (memcmp(&s_fb[base], &s_sent[base], OLED_W) == 0) continue;
        if (!send_page(page, &s_fb[base])) {
            s_avail = false;
            s_last_probe_us = esp_timer_get_time();
            return false;
        }
        memcpy(&s_sent[base], &s_fb[base], OLED_W);
    }
    return true;
}

/* ---- Public API --------------------------------------------------------- */

bool sh1107_hud_init(uint8_t default_sda, uint8_t default_scl, uint8_t rotation)
{
    s_def_sda = default_sda;
    s_def_scl = default_scl;
    s_rot     = rotation & 3U;
    memset(s_fb, 0, sizeof(s_fb));
    memset(s_sent, 0xFF, sizeof(s_sent));
    return try_bring_up();
}

void sh1107_hud_set_rotation(uint8_t rotation)
{
    s_rot = rotation & 3U;
    memset(s_sent, 0xFF, sizeof(s_sent));
}

uint8_t sh1107_hud_get_rotation(void)
{
    return s_rot;
}

bool sh1107_hud_available(void)
{
    return s_avail;
}

bool sh1107_hud_render(const sh1107_hud_data_t *d)
{
    if (!d) return false;
    char buf[32];

    fb_clear();

    /* Top inverted header bar: y = 0..13 */
    fb_fill_rect(0, 0, OLED_W, 13, true);
    snprintf(buf, sizeof(buf), "N%u C5-ZERO 5G:%u",
             (unsigned)d->node_id, (unsigned)d->hub_ch);
    fb_str(4, 3, buf, false, 20);

    /* Hub link status box: y = 16..31 */
    fb_rect(0, 16, OLED_W, 16, true);
    if (d->hub_locked) {
        snprintf(buf, sizeof(buf), "HUB:LOCK %ddB", (int)d->hub_rssi);
        fb_str(4, 20, buf, true, 15);
        /* 5-bar signal strength meter on right side */
        int bars = 1;
        if (d->hub_rssi >= -55)      bars = 5;
        else if (d->hub_rssi >= -65) bars = 4;
        else if (d->hub_rssi >= -75) bars = 3;
        else if (d->hub_rssi >= -85) bars = 2;
        for (int i = 0; i < 5; i++) {
            int bh = 2 + i * 2;
            int bx = 104 + i * 4;
            int by = 28 - bh;
            if (i < bars) fb_fill_rect(bx, by, 3, bh, true);
            else          fb_rect(bx, by, 3, bh, true);
        }
    } else {
        snprintf(buf, sizeof(buf), "HUB:SEARCH CH%u", (unsigned)d->hub_ch);
        fb_str(4, 20, buf, true, 20);
    }

    /* 2x2 counter grid: y = 34..81 */
    fb_rect(0, 34, 63, 23, true);
    fb_rect(65, 34, 63, 23, true);
    fb_rect(0, 59, 63, 23, true);
    fb_rect(65, 59, 63, 23, true);

    fb_str(4, 37, "2.4G:", true, 6);
    snprintf(buf, sizeof(buf), "%lu", (unsigned long)d->wifi_2g);
    fb_str(4, 47, buf, true, 9);

    fb_str(69, 37, "5GHZ:", true, 6);
    snprintf(buf, sizeof(buf), "%lu", (unsigned long)d->wifi_5g);
    fb_str(69, 47, buf, true, 9);

    fb_str(4, 62, "BLE5:", true, 6);
    snprintf(buf, sizeof(buf), "%lu", (unsigned long)d->ble_devs);
    fb_str(4, 72, buf, true, 9);

    fb_str(69, 62, "SWPS:", true, 6);
    snprintf(buf, sizeof(buf), "%lu", (unsigned long)d->sweeps);
    fb_str(69, 72, buf, true, 9);

    /* Packet link line: y = 86..93 */
    snprintf(buf, sizeof(buf), "TX:%lu D:%lu CH:%u",
             (unsigned long)d->tx_pkts,
             (unsigned long)d->drops,
             (unsigned)d->cur_ch);
    fb_str(2, 86, buf, true, 21);

    /* Bottom live discovery card: y = 98..127 */
    fb_rect(0, 98, OLED_W, 30, true);
    fb_fill_rect(0, 98, OLED_W, 11, true);
    fb_str(4, 100, d->last_hdr[0] ? d->last_hdr : "LAST DISCOVERY", false, 20);
    fb_str(4, 114, d->last_name[0] ? d->last_name : "SCANNING...", true, 20);

    return fb_flush();
}
