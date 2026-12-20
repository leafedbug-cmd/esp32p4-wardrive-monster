#include "gps.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board_config.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "wardrive.h"

static const char *TAG = "gps";

static volatile int64_t  s_last_nmea_us;
static volatile uint32_t s_rx_bytes;
static volatile uint8_t  s_sats_tracked;
static volatile uint8_t  s_gsv_gp;
static volatile uint8_t  s_gsv_bd;
static volatile uint8_t  s_gsv_gl;
static volatile uint8_t  s_gsv_ga;
static bool              s_logged_online;
static bool              s_logged_fix;

static int hex_nib(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* Verify NMEA-0183 XOR checksum between '$' (already stripped) and '*XX'. */
static bool nmea_checksum_ok(const char *body)
{
    const char *star = strchr(body, '*');
    if (!star || !star[1] || !star[2]) return false;
    int hi = hex_nib(star[1]);
    int lo = hex_nib(star[2]);
    if (hi < 0 || lo < 0) return false;
    uint8_t sum = 0;
    for (const char *p = body; p < star; p++) {
        sum ^= (uint8_t)(*p);
    }
    return sum == (uint8_t)((hi << 4) | lo);
}

/* Convert an NMEA ddmm.mmmm field + hemisphere to signed decimal degrees. */
static double nmea_coord(const char *field, char hemi)
{
    if (!field || !*field) return 0.0;
    double raw = atof(field);
    double deg = (double)((int)(raw / 100));
    double min = raw - deg * 100.0;
    double val = deg + min / 60.0;
    if (hemi == 'S' || hemi == 'W') val = -val;
    return val;
}

/* Split a sentence into comma fields in place. Returns the field count. */
static int split(char *s, char **f, int max)
{
    int n = 0;
    f[n++] = s;
    for (; *s && n < max; s++) {
        if (*s == ',') { *s = '\0'; f[n++] = s + 1; }
        else if (*s == '*') { *s = '\0'; break; }
    }
    return n;
}

/* GGA: fix quality, sats, HDOP, altitude. GSV: sats in view. RMC: valid fix. */
static void handle_sentence(char *s)
{
    static double last_alt = 0.0, last_hdop = 0.0;

    if (!nmea_checksum_ok(s)) return;
    s_last_nmea_us = esp_timer_get_time();

    char *f[24];
    int n = split(s, f, 24);
    if (n < 1) return;

    const char *type = f[0];
    if (!s_logged_online) {
        s_logged_online = true;
        ESP_LOGI(TAG, "NMEA stream online (%s)", type);
    }

    if (strstr(type, "GGA") && n >= 10) {
        if (f[7] && *f[7]) {
            int st = atoi(f[7]);
            s_sats_tracked = (uint8_t)(st < 0 ? 0 : (st > 99 ? 99 : st));
        }
        last_hdop = (f[8] && *f[8]) ? atof(f[8]) : last_hdop;
        last_alt  = (f[9] && *f[9]) ? atof(f[9]) : last_alt;
    } else if (strstr(type, "GSV") && n >= 4 && f[3] && *f[3]) {
        int sv = atoi(f[3]);
        uint8_t clamped = (uint8_t)(sv < 0 ? 0 : (sv > 64 ? 64 : sv));
        if (strncmp(type, "GP", 2) == 0)                        s_gsv_gp = clamped;
        else if (strncmp(type, "BD", 2) == 0 ||
                 strncmp(type, "GB", 2) == 0)                   s_gsv_bd = clamped;
        else if (strncmp(type, "GL", 2) == 0)                   s_gsv_gl = clamped;
        else if (strncmp(type, "GA", 2) == 0)                   s_gsv_ga = clamped;
    } else if (strstr(type, "TXT") && n >= 5 && f[4] && strstr(f[4], "ANTENNA")) {
        static char s_last_ant[24];
        if (strncmp(s_last_ant, f[4], sizeof(s_last_ant) - 1) != 0) {
            snprintf(s_last_ant, sizeof(s_last_ant), "%s", f[4]);
            ESP_LOGI(TAG, "GPS module status: %s", s_last_ant);
        }
    } else if (strstr(type, "RMC") && n >= 7) {
        bool valid = (f[2][0] == 'A');
        if (valid) {
            double lat = nmea_coord(f[3], f[4][0]);
            double lon = nmea_coord(f[5], f[6][0]);
            wardrive_set_position(lat, lon, last_alt, last_hdop, true);
            if (!s_logged_fix) {
                s_logged_fix = true;
                ESP_LOGI(TAG, "GPS fix acquired: %.6f, %.6f (sats=%u hdop=%.1f)",
                         lat, lon, (unsigned)s_sats_tracked, last_hdop);
            }
        } else {
            s_logged_fix = false;
            wardrive_set_position(0, 0, 0, 0, false);
        }
    }
}

static void gps_task(void *arg)
{
    (void)arg;
    uint8_t  buf[256];
    char     line[128];
    size_t   li = 0;

    static const gpio_num_t cand_pins[] = { GPS_PIN_RX, GPS_PIN_TX };
    static const int cand_bauds[] = { GPS_BAUD, 38400, 115200 };
    size_t pin_idx = 0, baud_idx = 0;
    int64_t last_try_us = esp_timer_get_time();

    for (;;) {
        int len = uart_read_bytes(GPS_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(200));
        if (len > 0) s_rx_bytes += (uint32_t)len;

        for (int i = 0; i < len; i++) {
            char c = (char)buf[i];
            if (c == '$') { li = 0; line[li++] = c; }
            else if (c == '\n' || c == '\r') {
                if (li > 6) { line[li] = '\0'; handle_sentence(line + 1); }
                li = 0;
            } else if (li > 0 && li < sizeof(line) - 1) {
                line[li++] = c;
            }
        }

        /* Auto-recover if TX/RX wires are swapped or a 38400/115200 module is attached */
        if (!gps_online() && (esp_timer_get_time() - last_try_us) >= 2500000LL) {
            baud_idx++;
            if (baud_idx >= sizeof(cand_bauds) / sizeof(cand_bauds[0])) {
                baud_idx = 0;
                pin_idx = (pin_idx + 1U) % (sizeof(cand_pins) / sizeof(cand_pins[0]));
            }
            uart_set_baudrate(GPS_UART_NUM, cand_bauds[baud_idx]);
            uart_set_pin(GPS_UART_NUM, UART_PIN_NO_CHANGE, cand_pins[pin_idx],
                         UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
            uart_flush_input(GPS_UART_NUM);
            li = 0;
            last_try_us = esp_timer_get_time();
        }
    }
}

esp_err_t gps_start(void)
{
    gpio_config_t in_cfg = {
        .pin_bit_mask = (1ULL << GPS_PIN_RX) | (1ULL << GPS_PIN_TX),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&in_cfg);

    uart_config_t cfg = {
        .baud_rate  = GPS_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(GPS_UART_NUM, 2048, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(GPS_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(GPS_UART_NUM, UART_PIN_NO_CHANGE, GPS_PIN_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    xTaskCreatePinnedToCore(gps_task, "gps", 4096, NULL, 3, NULL, 1);
    ESP_LOGI(TAG, "GPS UART%d up @ %d baud (RX=GPIO%d TX=GPIO%d)",
             GPS_UART_NUM, GPS_BAUD, GPS_PIN_RX, GPS_PIN_TX);
    return ESP_OK;
}

bool gps_online(void)
{
    int64_t last = s_last_nmea_us;
    if (last == 0) return false;
    return (esp_timer_get_time() - last) < 5000000LL;
}

uint32_t gps_rx_bytes(void)
{
    return s_rx_bytes;
}

uint8_t gps_sats_tracked(void)
{
    return s_sats_tracked;
}

uint8_t gps_sats_in_view(void)
{
    uint16_t tot = (uint16_t)s_gsv_gp + (uint16_t)s_gsv_bd +
                   (uint16_t)s_gsv_gl + (uint16_t)s_gsv_ga;
    if (s_sats_tracked > tot) tot = s_sats_tracked;
    return (uint8_t)(tot > 99 ? 99 : tot);
}
