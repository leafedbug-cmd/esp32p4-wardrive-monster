#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "c5_coproc";

/* XIAO ESP32-C5 edge pins wired to Waveshare ESP32-P4 I3C port (UART2). */
#define C5_UART_NUM      UART_NUM_1
#define C5_UART_TX_PIN   GPIO_NUM_11  /* XIAO D6 -> P4 GPIO33 (RX) */
#define C5_UART_RX_PIN   GPIO_NUM_12  /* XIAO D7 <- P4 GPIO32 (TX) */
#define C5_UART_BAUD     921600

#define XIAO_LED_GPIO    GPIO_NUM_27  /* active-low user LED ("L") */
#define WIFI_SCAN_MAX    64

static wifi_ap_record_t *s_wifi_recs;
static uint32_t          s_wifi5_sweeps;

static void uart_send_line(const char *line)
{
    if (!line || !*line) return;
    uart_write_bytes(C5_UART_NUM, line, strlen(line));
}

static void blink_led(int ms)
{
    gpio_set_level(XIAO_LED_GPIO, 0); /* active low */
    vTaskDelay(pdMS_TO_TICKS(ms));
    gpio_set_level(XIAO_LED_GPIO, 1);
}

static void sanitize_field(const uint8_t *in, char *out, size_t out_sz)
{
    size_t o = 0;
    for (size_t i = 0; i < 32 && in[i] != '\0' && o + 1 < out_sz; i++) {
        uint8_t c = in[i];
        if (c == ',' || c == '\r' || c == '\n' || c < 0x20 || c >= 0x7F) {
            out[o++] = ' ';
        } else {
            out[o++] = (char)c;
        }
    }
    out[o] = '\0';
}

static void run_wifi5_sweep(void)
{
    wifi_scan_config_t cfg = {
        .ssid = NULL,
        .bssid = NULL,
        .channel = 0,
        .show_hidden = true,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active = { .min = 50, .max = 110 },
    };

    if (esp_wifi_scan_start(&cfg, true) == ESP_OK) {
        uint16_t num = WIFI_SCAN_MAX;
        if (esp_wifi_scan_get_ap_records(&num, s_wifi_recs) == ESP_OK) {
            char ssid[36];
            char line[128];
            uint16_t emitted = 0;
            for (uint16_t i = 0; i < num; i++) {
                const wifi_ap_record_t *r = &s_wifi_recs[i];
                if (r->primary <= 14) continue; /* dedicated 5 GHz only */
                sanitize_field(r->ssid, ssid, sizeof(ssid));
                snprintf(line, sizeof(line),
                         "W,%02X%02X%02X%02X%02X%02X,%u,%u,%d,%s\n",
                         r->bssid[0], r->bssid[1], r->bssid[2],
                         r->bssid[3], r->bssid[4], r->bssid[5],
                         (unsigned)r->authmode, (unsigned)r->primary,
                         (int)r->rssi, ssid);
                uart_send_line(line);
                emitted++;
            }
            s_wifi5_sweeps++;
            ESP_LOGI(TAG, "5G sweep #%lu: %u APs",
                     (unsigned long)s_wifi5_sweeps, (unsigned)emitted);
        }
    } else {
        ESP_LOGW(TAG, "5G scan_start failed");
        vTaskDelay(pdMS_TO_TICKS(250));
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "XIAO ESP32-C5 dedicated 5 GHz Wi-Fi 6 scanner starting");

    gpio_config_t led = {
        .pin_bit_mask = 1ULL << XIAO_LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&led);
    gpio_set_level(XIAO_LED_GPIO, 1);

    uart_config_t ucfg = {
        .baud_rate = C5_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(C5_UART_NUM, 1024, 2048, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(C5_UART_NUM, &ucfg));
    ESP_ERROR_CHECK(uart_set_pin(C5_UART_NUM, C5_UART_TX_PIN, C5_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    s_wifi_recs = malloc(sizeof(wifi_ap_record_t) * WIFI_SCAN_MAX);
    if (!s_wifi_recs) {
        ESP_LOGE(TAG, "out of memory");
        return;
    }

    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&ic));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_start());
    if (esp_wifi_set_band_mode(WIFI_BAND_MODE_5G_ONLY) != ESP_OK) {
        ESP_LOGW(TAG, "WIFI_BAND_MODE_5G_ONLY failed; filtering ch > 14 in SW");
    }

    /* Announce immediately on boot so P4 sees C5 online right away. */
    uart_send_line("HB,0,0,0,0\n");

    for (;;) {
        run_wifi5_sweep();

        uint32_t up_s = (uint32_t)(esp_timer_get_time() / 1000000ULL);
        char hb[64];
        snprintf(hb, sizeof(hb), "HB,%lu,%lu,0,0\n",
                 (unsigned long)up_s,
                 (unsigned long)s_wifi5_sweeps);
        uart_send_line(hb);
        blink_led(15);
    }
}
