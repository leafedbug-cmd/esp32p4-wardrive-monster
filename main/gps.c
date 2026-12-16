#include "gps.h"

#include <stdlib.h>
#include <string.h>

#include "board_config.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "wardrive.h"

static const char *TAG = "gps";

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

/* GGA: fix quality, altitude, HDOP. RMC: position validity + lat/lon. We use
 * RMC for the lat/lon validity gate and GGA for altitude/accuracy. */
static void handle_sentence(char *s)
{
    static double last_alt = 0.0, last_hdop = 0.0;
    char *f[24];
    int n = split(s, f, 24);
    if (n < 1) return;

    const char *type = f[0];
    if (strstr(type, "GGA") && n >= 10) {
        /* f[8] = altitude (optional), f[7] = sats, f[6] = fix quality */
        last_alt  = f[9] && *f[9] ? atof(f[9]) : last_alt;
        /* HDOP sits in field 8 for GGA */
        last_hdop = f[8] && *f[8] ? atof(f[8]) : last_hdop;
    } else if ((strstr(type, "RMC")) && n >= 7) {
        bool valid = (f[2][0] == 'A');
        if (valid) {
            double lat = nmea_coord(f[3], f[4][0]);
            double lon = nmea_coord(f[5], f[6][0]);
            wardrive_set_position(lat, lon, last_alt, last_hdop, true);
        } else {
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

    for (;;) {
        int len = uart_read_bytes(GPS_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(200));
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
    }
}

esp_err_t gps_start(void)
{
    uart_config_t cfg = {
        .baud_rate = GPS_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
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
