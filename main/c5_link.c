#include "c5_link.h"

#include <ctype.h>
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
#include "node_fleet.h"
#include "node_proto.h"
#include "wardrive.h"

static const char *TAG = "c5_link";

static volatile int64_t    s_last_seen_us;
static volatile uint32_t   s_wifi5_sweeps;
static volatile uint32_t   s_z154_sweeps;
static volatile uint32_t   s_rx_bytes;
static bool                s_logged_online;
static uint8_t             s_line_logs;
static volatile bool       s_locked;
static volatile gpio_num_t s_active_rx = C5_PIN_RX;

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
        ESP_LOGI(TAG, "C5 link online (RX=GPIO%d)", (int)s_active_rx);
    }
}

/* Split `line` in place on `,` up to `max` fields; last field keeps any
 * remaining commas so SSIDs or labels aren't truncated. */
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
        ESP_LOGI(TAG, "C5 rx: %s", line);
    }

    if (strncmp(line, "HB,", 3) == 0) {
        char *f[5];
        if (split_csv(line, f, 5) >= 4) {
            s_wifi5_sweeps = (uint32_t)strtoul(f[2], NULL, 10);
            s_z154_sweeps  = (uint32_t)strtoul(f[3], NULL, 10);
            note_seen();
        }
        return;
    }

    if (strncmp(line, "W,", 2) == 0) {
        /* W,<12HEX-BSSID>,<auth>,<ch>,<rssi>,<ssid> */
        char *f[6];
        int n = split_csv(line, f, 6);
        if (n >= 5) {
            uint8_t bssid[6];
            if (parse_mac12(f[1], bssid)) {
                uint8_t auth = (uint8_t)atoi(f[2]);
                uint8_t ch   = (uint8_t)atoi(f[3]);
                int8_t  rssi = (int8_t)atoi(f[4]);
                const char *ssid = (n >= 6) ? f[5] : "";
                wardrive_log_wifi(bssid, ssid, auth, ch, rssi);
                note_seen();
            }
        }
        return;
    }

    if (strncmp(line, "HUB,", 4) == 0) {
        /* HUB,<up_s>,<rx_pkts>,<obs_fwd>,<hub_ch>,<active_mask>,<12HEX-MAC> */
        char *f[7];
        if (split_csv(line, f, 7) >= 7) {
            c6_hub_hb_t hb;
            memset(&hb, 0, sizeof(hb));
            hb.uptime_s          = (uint32_t)strtoul(f[1], NULL, 10);
            hb.espnow_rx_pkts    = (uint32_t)strtoul(f[2], NULL, 10);
            hb.obs_forwarded     = (uint32_t)strtoul(f[3], NULL, 10);
            hb.hub_channel       = (uint8_t)atoi(f[4]);
            hb.active_nodes_mask = (uint8_t)atoi(f[5]);
            (void)parse_mac12(f[6], hb.hub_mac);
            node_fleet_on_hub_hb(&hb);
            note_seen();
        }
        return;
    }

    if (strncmp(line, "NHB,", 4) == 0) {
        /* NHB,<node_id>,<link_rssi>,<cur_ch>,<up_s>,<wifi_aps>,<ble_devs>,<sweeps>,<tx_pkts>,<drops>,<12HEX-MAC> */
        char *f[11];
        if (split_csv(line, f, 11) >= 11) {
            c6_node_hb_t nhb;
            memset(&nhb, 0, sizeof(nhb));
            nhb.node_id   = (uint8_t)atoi(f[1]);
            if (nhb.node_id < 1 || nhb.node_id > WN_MAX_NODES) return;
            nhb.link_rssi = (int8_t)atoi(f[2]);
            nhb.cur_ch    = (uint8_t)atoi(f[3]);
            nhb.uptime_s  = (uint32_t)strtoul(f[4], NULL, 10);
            nhb.wifi_aps  = (uint32_t)strtoul(f[5], NULL, 10);
            nhb.ble_devs  = (uint32_t)strtoul(f[6], NULL, 10);
            nhb.sweeps    = (uint32_t)strtoul(f[7], NULL, 10);
            nhb.tx_pkts   = (uint32_t)strtoul(f[8], NULL, 10);
            nhb.drops     = (uint32_t)strtoul(f[9], NULL, 10);
            (void)parse_mac12(f[10], nhb.node_mac);
            if (node_fleet_on_node_hb(&nhb)) {
                wardrive_note_sweep();
            }
            note_seen();
        }
        return;
    }

    if (strncmp(line, "NOBS,", 5) == 0) {
        /* NOBS,<node_id>,<link_rssi>,<kind>,<auth>,<ch>,<obs_rssi>,<flags>,<12HEX-ADDR>,<name> */
        char *f[10];
        int n = split_csv(line, f, 10);
        if (n >= 9) {
            int node_id_i  = atoi(f[1]);
            int link_rssi_i = atoi(f[2]);
            int kind_i     = atoi(f[3]);
            int auth_i     = atoi(f[4]);
            int ch_i       = atoi(f[5]);
            int obs_rssi_i = atoi(f[6]);
            if (node_id_i < 1 || node_id_i > (int)WN_MAX_NODES ||
                kind_i < 0 || kind_i > (int)WN_OBS_BLE ||
                ch_i < 0 || ch_i > 177 ||
                obs_rssi_i > 0 || obs_rssi_i < -127) {
                return;
            }
            uint8_t node_id   = (uint8_t)node_id_i;
            int8_t  link_rssi = (int8_t)link_rssi_i;
            uint8_t kind      = (uint8_t)kind_i;
            uint8_t auth      = (uint8_t)auth_i;
            uint8_t ch        = (uint8_t)ch_i;
            int8_t  obs_rssi  = (int8_t)obs_rssi_i;
            uint8_t addr[6];
            if (parse_mac12(f[8], addr)) {
                const char *name = (n >= 10) ? f[9] : "";
                node_fleet_on_node_obs(node_id, link_rssi, kind);
                if (kind == WN_OBS_WIFI) {
                    wardrive_log_wifi_src(node_id, addr, name, auth, ch, obs_rssi);
                } else if (kind == WN_OBS_BLE) {
                    wardrive_log_ble_src(node_id, addr, name, obs_rssi, false);
                }
                note_seen();
            }
        }
        return;
    }

    /* Matter/BLE (B,) and Thread/802.15.4 (Z,) intentionally removed from C5. */
}

static void c5_link_task(void *arg)
{
    (void)arg;
    uint8_t    buf[256];
    char       line[224];
    size_t     li = 0;
    gpio_num_t active_rx = C5_PIN_RX;
    int64_t    last_switch_us = esp_timer_get_time();

    for (;;) {
        int len = uart_read_bytes(C5_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(100));
        if (len > 0) {
            s_rx_bytes += (uint32_t)len;
        }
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
                /* Overlong line: discard until next newline. */
                li = 0;
            }
        }

        if (!s_locked && (esp_timer_get_time() - last_switch_us) >= 13000000) {
            active_rx = (active_rx == C5_PIN_RX) ? C5_PIN_TX : C5_PIN_RX;
            s_active_rx = active_rx;
            ESP_LOGI(TAG, "C5 probe: switching RX -> GPIO%d (lvl32=%d lvl33=%d rx=%luB)",
                     (int)active_rx, gpio_get_level(C5_PIN_TX),
                     gpio_get_level(C5_PIN_RX), (unsigned long)s_rx_bytes);
            uart_set_pin(C5_UART_NUM, UART_PIN_NO_CHANGE, active_rx,
                         UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
            uart_flush_input(C5_UART_NUM);
            li = 0;
            last_switch_us = esp_timer_get_time();
        }
    }
}

esp_err_t c5_link_start(void)
{
    gpio_config_t in_cfg = {
        .pin_bit_mask = (1ULL << C5_PIN_TX) | (1ULL << C5_PIN_RX),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&in_cfg);

    uart_config_t cfg = {
        .baud_rate = C5_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(C5_UART_NUM, 4096, 0, 0, NULL, 0);
    if (err != ESP_OK) return err;
    err = uart_param_config(C5_UART_NUM, &cfg);
    if (err != ESP_OK) return err;
    err = uart_set_pin(C5_UART_NUM, UART_PIN_NO_CHANGE, C5_PIN_RX,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) return err;

    s_active_rx = C5_PIN_RX;
    xTaskCreatePinnedToCore(c5_link_task, "c5_link", 4096, NULL, 4, NULL, 1);
    ESP_LOGI(TAG, "C5 UART%d up @ %d baud (probe RX=GPIO%d/GPIO%d, lvl32=%d lvl33=%d)",
             C5_UART_NUM, C5_UART_BAUD, C5_PIN_RX, C5_PIN_TX,
             gpio_get_level(C5_PIN_TX), gpio_get_level(C5_PIN_RX));
    return ESP_OK;
}

bool c5_link_online(void)
{
    int64_t last = s_last_seen_us;
    if (last == 0) return false;
    return (esp_timer_get_time() - last) < 30000000;
}

void c5_link_stats(uint32_t *wifi5_sweeps, uint32_t *z154_sweeps)
{
    if (wifi5_sweeps) *wifi5_sweeps = s_wifi5_sweeps;
    if (z154_sweeps)  *z154_sweeps  = s_z154_sweeps;
}

uint32_t c5_link_rx_bytes(void)
{
    return s_rx_bytes;
}
