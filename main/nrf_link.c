#include "nrf_link.h"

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

static const char *TAG = "nrf_link";

static volatile int64_t    s_last_seen_us;
static volatile uint32_t   s_rx_bytes;
static volatile uint32_t   s_pkts;
static volatile uint32_t   s_coded_pkts;
static volatile uint32_t   s_ext_pkts;
static bool                s_logged_online;
static uint8_t             s_line_logs;
static volatile bool       s_locked;
static volatile gpio_num_t s_active_rx = NRF_PIN_RX;

static const gpio_num_t k_rx_candidates[] = {
    GPIO_NUM_26, GPIO_NUM_27, GPIO_NUM_24, GPIO_NUM_25,
    GPIO_NUM_47, GPIO_NUM_36, GPIO_NUM_32
};
#define NUM_RX_CANDIDATES (sizeof(k_rx_candidates) / sizeof(k_rx_candidates[0]))

static int hex_nibble(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static bool parse_mac12(const char *s, uint8_t out[6])
{
    if (!s || strlen(s) < 12) return false;
    for (int i = 0; i < 6; i++) {
        int hi = hex_nibble(s[i * 2]);
        int lo = hex_nibble(s[i * 2 + 1]);
        if (hi < 0 || lo < 0) return false;
        out[i] = (uint8_t)((hi << 4) | lo);
    }
    return true;
}

static void note_seen(void)
{
    s_last_seen_us = esp_timer_get_time();
    s_locked = true;
    if (!s_logged_online) {
        s_logged_online = true;
        ESP_LOGI(TAG, "nRF52840 link online (RX=GPIO%d)", (int)s_active_rx);
    }
}

static int split_csv(char *line, char **f, int max)
{
    int n = 0;
    f[n++] = line;
    for (char *p = line; *p && n < max; p++) {
        if (*p == ',') {
            *p = '\0';
            f[n++] = p + 1;
        }
    }
    return n;
}

static void handle_line(char *line)
{
    if (!line || !*line) return;
    if (s_line_logs < 5) {
        s_line_logs++;
        ESP_LOGI(TAG, "nRF rx: %s", line);
    }

    if (strncmp(line, "B,", 2) == 0) {
        /* B,<12HEX-MAC>,<rssi>,<matter01>,<name> */
        char *f[5];
        int n = split_csv(line, f, 5);
        if (n >= 4) {
            uint8_t mac[6];
            if (parse_mac12(f[1], mac)) {
                int8_t rssi = (int8_t)atoi(f[2]);
                bool matter = (atoi(f[3]) != 0);
                const char *name = (n >= 5) ? f[4] : "";
                wardrive_log_ble(mac, name, rssi, matter);
                note_seen();
            }
        }
        return;
    }

    if (strncmp(line, "HB,", 3) == 0) {
        /* HB,<uptime_s>,<pkts>,<unique_devs>,<coded_pkts>,<ext_pkts>,<matter_devs> */
        char *f[7];
        int n = split_csv(line, f, 7);
        if (n >= 6) {
            s_pkts       = (uint32_t)strtoul(f[2], NULL, 10);
            s_coded_pkts = (uint32_t)strtoul(f[4], NULL, 10);
            s_ext_pkts   = (uint32_t)strtoul(f[5], NULL, 10);
            note_seen();
        }
        return;
    }
}

static void nrf_link_task(void *arg)
{
    (void)arg;
    uint8_t    buf[256];
    char       line[160];
    size_t     li = 0;
    size_t     cand_idx = 0;
    gpio_num_t active_rx = k_rx_candidates[0];
    int64_t    last_switch_us = esp_timer_get_time();
    int64_t    last_gps_warn_us = 0;
    int64_t    last_cycle_log_us = esp_timer_get_time();

    for (;;) {
        TickType_t wait_ticks = s_locked ? pdMS_TO_TICKS(100) : pdMS_TO_TICKS(20);
        int len = uart_read_bytes(NRF_UART_NUM, buf, sizeof(buf), wait_ticks);
        if (len > 0) {
            s_rx_bytes += (uint32_t)len;
            for (int i = 0; i < len; i++) {
                char c = (char)buf[i];
                if (c == '\r' || c == '\n') {
                    if (li > 0) {
                        line[li] = '\0';
                        handle_line(line);
                        li = 0;
                    }
                } else if (li < sizeof(line) - 1) {
                    line[li++] = c;
                } else {
                    li = 0;
                }
            }
            continue;
        }

        if (s_locked) continue;

        int64_t now = esp_timer_get_time();
        bool switched = false;

        /* Instant edge-lock: switch immediately to any candidate pin pulled LOW. */
        for (size_t k = 0; k < NUM_RX_CANDIDATES; k++) {
            gpio_num_t pin = k_rx_candidates[k];
            if (pin != active_rx && gpio_get_level(pin) == 0) {
                cand_idx = k;
                active_rx = pin;
                s_active_rx = active_rx;
                ESP_LOGI(TAG, "nRF activity detected -> switching RX to GPIO%d", (int)pin);
                uart_set_pin(NRF_UART_NUM, UART_PIN_NO_CHANGE, active_rx,
                             UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
                uart_flush_input(NRF_UART_NUM);
                li = 0;
                last_switch_us = now;
                switched = true;
                break;
            }
        }

        if ((gpio_get_level(GPIO_NUM_48) == 0 || gpio_get_level(GPIO_NUM_0) == 0) &&
            (now - last_gps_warn_us) >= 3000000) {
            last_gps_warn_us = now;
            if (gpio_get_level(GPIO_NUM_48) == 0) {
                ESP_LOGW(TAG, "Activity seen on GPIO48 (GPS RX pin)!");
            }
            if (gpio_get_level(GPIO_NUM_0) == 0) {
                ESP_LOGW(TAG, "Activity seen on GPIO0 (BOOT strap pin)!");
            }
        }

        if (!switched && (now - last_switch_us) >= 1500000) {
            cand_idx = (cand_idx + 1U) % NUM_RX_CANDIDATES;
            active_rx = k_rx_candidates[cand_idx];
            s_active_rx = active_rx;
            uart_set_pin(NRF_UART_NUM, UART_PIN_NO_CHANGE, active_rx,
                         UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
            uart_flush_input(NRF_UART_NUM);
            li = 0;
            last_switch_us = now;

            if (cand_idx == 0 && (now - last_cycle_log_us) >= 1000000) {
                last_cycle_log_us = now;
                ESP_LOGI(TAG, "nRF probe cycle rx=%luB lvls[26=%d 27=%d 24=%d 25=%d 47=%d 36=%d 32=%d]",
                         (unsigned long)s_rx_bytes,
                         gpio_get_level(GPIO_NUM_26), gpio_get_level(GPIO_NUM_27),
                         gpio_get_level(GPIO_NUM_24), gpio_get_level(GPIO_NUM_25),
                         gpio_get_level(GPIO_NUM_47), gpio_get_level(GPIO_NUM_36),
                         gpio_get_level(GPIO_NUM_32));
            }
        }
    }
}

esp_err_t nrf_link_start(void)
{
    /* Enable internal pull-ups on all candidate RX pins so idle lines stay
     * HIGH (this also disables the USB PHY pads on GPIO24/25 and GPIO26/27). */
    uint64_t mask = 0;
    for (size_t k = 0; k < NUM_RX_CANDIDATES; k++) {
        mask |= (1ULL << k_rx_candidates[k]);
    }
    gpio_config_t in_cfg = {
        .pin_bit_mask = mask,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&in_cfg);

    uart_config_t cfg = {
        .baud_rate = NRF_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(NRF_UART_NUM, 4096, 256, 0, NULL, 0);
    if (err != ESP_OK) return err;
    err = uart_param_config(NRF_UART_NUM, &cfg);
    if (err != ESP_OK) return err;
    err = uart_set_pin(NRF_UART_NUM, UART_PIN_NO_CHANGE, k_rx_candidates[0],
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) return err;

    s_active_rx = k_rx_candidates[0];
    xTaskCreatePinnedToCore(nrf_link_task, "nrf_link", 4096, NULL, 4, NULL, 1);
    ESP_LOGI(TAG, "nRF UART%d up @ %d baud (7-pin probe RX=GPIO%d.., lvl26=%d lvl27=%d)",
             NRF_UART_NUM, NRF_UART_BAUD, (int)k_rx_candidates[0],
             gpio_get_level(NRF_PIN_RX), gpio_get_level(NRF_PIN_TX));
    return ESP_OK;
}

bool nrf_link_online(void)
{
    int64_t last = s_last_seen_us;
    if (last == 0) return false;
    return (esp_timer_get_time() - last) < 10000000;
}

uint32_t nrf_link_rx_bytes(void)
{
    return s_rx_bytes;
}

void nrf_link_stats(uint32_t *pkts, uint32_t *coded_pkts, uint32_t *ext_pkts)
{
    if (pkts)       *pkts       = s_pkts;
    if (coded_pkts) *coded_pkts = s_coded_pkts;
    if (ext_pkts)   *ext_pkts   = s_ext_pkts;
}
