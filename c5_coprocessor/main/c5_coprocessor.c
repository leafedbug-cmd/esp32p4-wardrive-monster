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
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "node_proto.h"

static const char *TAG = "c5_coproc";

/* XIAO ESP32-C5 edge pins wired to Waveshare ESP32-P4 I3C port (UART2). */
#define C5_UART_NUM      UART_NUM_1
#define C5_UART_TX_PIN   GPIO_NUM_11  /* XIAO D6 -> P4 GPIO33 (RX) */
#define C5_UART_RX_PIN   GPIO_NUM_12  /* XIAO D7 <- P4 GPIO32 (TX) */
#define C5_UART_BAUD     921600

#define XIAO_LED_GPIO    GPIO_NUM_27  /* active-low user LED ("L") */
#define WIFI_SCAN_MAX    64
#define ESPNOW_Q_LEN     64
#define MAX_HUB_PEERS    12
#define NODE_ACTIVE_US   12000000LL
#define NODE_2G_BOOST_US 15000000LL

/* Interleave passive DFS channels with active non-DFS channels to avoid long
 * back-to-back DFS dead windows for the ESP-NOW hub. */
static const uint8_t CHANNELS_5G[] = {
    36, 52, 40, 56, 44, 60, 48, 64,
    149, 100, 153, 104, 157, 108, 161, 112, 165, 116,
    120, 124, 128, 132, 136, 140, 144
};
#define NUM_CH_5G (sizeof(CHANNELS_5G) / sizeof(CHANNELS_5G[0]))

static const uint8_t BROADCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

typedef struct {
    uint8_t  src_mac[6];
    int8_t   rssi;
    uint8_t  rx_ch;
    uint16_t len;
    uint8_t  data[WN_AIR_MAX_SIZE];
} espnow_rx_msg_t;

static wifi_ap_record_t *s_wifi_recs;
static QueueHandle_t     s_espnow_q;
static uint8_t           s_hub_mac[6];
static uint8_t           s_peer_count;

static volatile uint8_t  s_cur_hub_ch = WN_ESPNOW_CHANNEL_5G;
static volatile uint32_t s_tx_5g_ok;
static volatile uint32_t s_tx_2g_ok;
static volatile uint32_t s_tx_fail;

static uint32_t          s_wifi5_sweeps;
static uint32_t          s_espnow_rx_pkts;
static uint32_t          s_obs_forwarded;
static int64_t           s_node_last_us[WN_MAX_NODES + 1];
static int64_t           s_last_2g_node_us;

static bool is_dfs_5g(uint8_t ch)
{
    return (ch >= 52 && ch <= 144);
}

static void uart_send_line(const char *line)
{
    if (!line || !*line) return;
    uart_write_bytes(C5_UART_NUM, line, strlen(line));
}

static void sanitize_field(const uint8_t *in, size_t max_in, char *out, size_t out_sz)
{
    size_t o = 0;
    for (size_t i = 0; i < max_in && in[i] != '\0' && o + 1 < out_sz; i++) {
        uint8_t c = in[i];
        if (c == ',' || c == '\r' || c == '\n' || c < 0x20 || c >= 0x7F) {
            out[o++] = ' ';
        } else {
            out[o++] = (char)c;
        }
    }
    out[o] = '\0';
}

static uint8_t compute_active_mask(int64_t now_us)
{
    uint8_t mask = 0;
    for (uint8_t id = 1; id <= WN_MAX_NODES; id++) {
        if (s_node_last_us[id] > 0 && (now_us - s_node_last_us[id]) < NODE_ACTIVE_US) {
            mask |= (uint8_t)(1U << (id - 1U));
        }
    }
    return mask;
}

static void ensure_peer(const uint8_t mac[6])
{
    if (!mac || esp_now_is_peer_exist(mac)) return;
    if (s_peer_count >= MAX_HUB_PEERS) return;
    esp_now_peer_info_t peer = { 0 };
    memcpy(peer.peer_addr, mac, 6);
    peer.channel = 0; /* follow current tuned channel (5G 149 or 2G 1) */
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) == ESP_OK) {
        s_peer_count++;
        ESP_LOGI(TAG, "Added ESP-NOW peer %02X:%02X:%02X:%02X:%02X:%02X (%u/%u)",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                 (unsigned)s_peer_count, (unsigned)MAX_HUB_PEERS);
    }
}

static void on_espnow_send(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
    (void)tx_info;
    if (status == ESP_NOW_SEND_SUCCESS) {
        if (s_cur_hub_ch >= 36) {
            s_tx_5g_ok++;
        } else {
            s_tx_2g_ok++;
        }
    } else {
        s_tx_fail++;
    }
}

static void on_espnow_recv(const esp_now_recv_info_t *info, const uint8_t *data, int data_len)
{
    if (!info || !info->src_addr || !data || data_len < 4 || data_len > (int)WN_AIR_MAX_SIZE) {
        return;
    }
    if (data[0] != WN_AIR_MAGIC0 || data[1] != WN_AIR_MAGIC1 || data[2] != WN_AIR_VER) {
        return;
    }
    espnow_rx_msg_t msg;
    memcpy(msg.src_mac, info->src_addr, 6);
    msg.rssi  = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : -100;
    msg.rx_ch = info->rx_ctrl ? (uint8_t)info->rx_ctrl->channel : s_cur_hub_ch;
    msg.len   = (uint16_t)data_len;
    memcpy(msg.data, data, (size_t)data_len);
    (void)xQueueSend(s_espnow_q, &msg, 0);
}

static void send_hub_beacon(const uint8_t dst_mac[6], uint8_t hub_ch, int64_t now_us)
{
    wn_hub_beacon_t b = {
        .hub_channel       = hub_ch,
        .active_nodes_mask = compute_active_mask(now_us),
        .flags             = 0,
        .hub_uptime_s      = (uint32_t)(now_us / 1000000LL),
        .hub_rx_pkts       = s_espnow_rx_pkts,
    };
    uint8_t pkt[WN_AIR_BEACON_SIZE];
    size_t n = wn_air_encode_beacon(pkt, &b);
    esp_err_t err = esp_now_send(dst_mac, pkt, n);
    if (err != ESP_OK) {
        s_tx_fail++;
        ESP_LOGW(TAG, "esp_now_send beacon ch=%u failed: %s",
                 (unsigned)hub_ch, esp_err_to_name(err));
    }
}

static void drain_espnow_window(uint8_t hub_ch, uint32_t dwell_ms)
{
    s_cur_hub_ch = hub_ch;
    esp_err_t ch_err = esp_wifi_set_channel(hub_ch, WIFI_SECOND_CHAN_NONE);
    if (ch_err != ESP_OK) {
        ESP_LOGW(TAG, "esp_wifi_set_channel(%u) failed: %s",
                 (unsigned)hub_ch, esp_err_to_name(ch_err));
        return;
    }

    int64_t start_us    = esp_timer_get_time();
    int64_t deadline_us = start_us + (int64_t)dwell_ms * 1000LL;
    int64_t max_end_us  = start_us + (int64_t)(dwell_ms + 60U) * 1000LL;

    send_hub_beacon(BROADCAST_MAC, hub_ch, start_us);

    espnow_rx_msg_t msg;
    char name[36];
    char line[192];

    for (;;) {
        int64_t now_us = esp_timer_get_time();
        int64_t rem_us = deadline_us - now_us;
        if (rem_us <= 0) break;

        TickType_t wait_ticks = pdMS_TO_TICKS((uint32_t)((rem_us + 999LL) / 1000LL));
        if (wait_ticks == 0) wait_ticks = 1;

        if (xQueueReceive(s_espnow_q, &msg, wait_ticks) != pdTRUE) {
            continue;
        }

        now_us = esp_timer_get_time();
        uint8_t ptype = msg.data[3];
        if (ptype == WN_PKT_NODE_BATCH) {
            wn_node_batch_t batch;
            if (wn_air_decode_batch(msg.data, msg.len, &batch) &&
                batch.node_id >= 1 && batch.node_id <= WN_MAX_NODES) {
                s_espnow_rx_pkts++;
                s_node_last_us[batch.node_id] = now_us;
                if (hub_ch <= 14 || msg.rx_ch <= 14) {
                    s_last_2g_node_us = now_us;
                }
                ensure_peer(msg.src_mac);

                for (uint8_t i = 0; i < batch.count; i++) {
                    const wn_obs_item_t *it = &batch.items[i];
                    sanitize_field((const uint8_t *)it->name, it->name_len, name, sizeof(name));
                    snprintf(line, sizeof(line),
                             "NOBS,%u,%d,%u,%u,%u,%d,%u,%02X%02X%02X%02X%02X%02X,%s\n",
                             (unsigned)batch.node_id,
                             (int)msg.rssi,
                             (unsigned)it->kind,
                             (unsigned)it->auth,
                             (unsigned)it->channel,
                             (int)it->rssi,
                             (unsigned)it->obs_flags,
                             it->addr[0], it->addr[1], it->addr[2],
                             it->addr[3], it->addr[4], it->addr[5],
                             name);
                    uart_send_line(line);
                    s_obs_forwarded++;
                }

                int64_t ext = now_us + 25000LL;
                if (ext > max_end_us) ext = max_end_us;
                if (ext > deadline_us) deadline_us = ext;
            }
        } else if (ptype == WN_PKT_NODE_HB) {
            wn_node_hb_t nhb;
            if (wn_air_decode_hb(msg.data, msg.len, &nhb) &&
                nhb.node_id >= 1 && nhb.node_id <= WN_MAX_NODES) {
                s_espnow_rx_pkts++;
                s_node_last_us[nhb.node_id] = now_us;
                if (hub_ch <= 14 || msg.rx_ch <= 14) {
                    s_last_2g_node_us = now_us;
                }
                ensure_peer(msg.src_mac);

                /* Immediate unicast beacon reply lets node lock in < 5 ms */
                send_hub_beacon(msg.src_mac, hub_ch, now_us);

                snprintf(line, sizeof(line),
                         "NHB,%u,%d,%u,%lu,%lu,%lu,%lu,%lu,%lu,%02X%02X%02X%02X%02X%02X\n",
                         (unsigned)nhb.node_id,
                         (int)msg.rssi,
                         (unsigned)nhb.cur_ch,
                         (unsigned long)nhb.uptime_s,
                         (unsigned long)nhb.wifi_aps,
                         (unsigned long)nhb.ble_devs,
                         (unsigned long)nhb.sweeps,
                         (unsigned long)nhb.tx_pkts,
                         (unsigned long)nhb.drops,
                         nhb.node_mac[0], nhb.node_mac[1], nhb.node_mac[2],
                         nhb.node_mac[3], nhb.node_mac[4], nhb.node_mac[5]);
                uart_send_line(line);

                int64_t ext = now_us + 25000LL;
                if (ext > max_end_us) ext = max_end_us;
                if (ext > deadline_us) deadline_us = ext;
            }
        }
    }
}

static uint16_t scan_one_5g_channel(uint8_t ch)
{
    wifi_scan_config_t cfg = { 0 };
    cfg.channel     = ch;
    cfg.show_hidden = true;
    if (is_dfs_5g(ch)) {
        cfg.scan_type         = WIFI_SCAN_TYPE_PASSIVE;
        cfg.scan_time.passive = 80;
    } else {
        cfg.scan_type            = WIFI_SCAN_TYPE_ACTIVE;
        cfg.scan_time.active.min = 35;
        cfg.scan_time.active.max = 65;
    }

    uint16_t emitted = 0;
    if (esp_wifi_scan_start(&cfg, true) == ESP_OK) {
        uint16_t num = WIFI_SCAN_MAX;
        if (esp_wifi_scan_get_ap_records(&num, s_wifi_recs) == ESP_OK) {
            char ssid[36];
            char line[128];
            for (uint16_t i = 0; i < num; i++) {
                const wifi_ap_record_t *r = &s_wifi_recs[i];
                if (r->primary <= 14) continue; /* dedicated 5 GHz only */
                sanitize_field(r->ssid, 32, ssid, sizeof(ssid));
                snprintf(line, sizeof(line),
                         "W,%02X%02X%02X%02X%02X%02X,%u,%u,%d,%s\n",
                         r->bssid[0], r->bssid[1], r->bssid[2],
                         r->bssid[3], r->bssid[4], r->bssid[5],
                         (unsigned)r->authmode, (unsigned)r->primary,
                         (int)r->rssi, ssid);
                uart_send_line(line);
                emitted++;
            }
        }
    }
    return emitted;
}

void app_main(void)
{
    ESP_LOGI(TAG, "XIAO ESP32-C5 5 GHz scanner + dual-band ESP-NOW hub (5G ch%u + 2G ch%u)",
             (unsigned)WN_ESPNOW_CHANNEL_5G, (unsigned)WN_ESPNOW_CHANNEL);

    gpio_config_t led = {
        .pin_bit_mask = 1ULL << XIAO_LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&led);
    gpio_set_level(XIAO_LED_GPIO, 1); /* off (active low) */

    uart_config_t ucfg = {
        .baud_rate = C5_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(C5_UART_NUM, 1024, 4096, 0, NULL, 0));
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
    s_espnow_q  = xQueueCreate(ESPNOW_Q_LEN, sizeof(espnow_rx_msg_t));
    if (!s_wifi_recs || !s_espnow_q) {
        ESP_LOGE(TAG, "out of memory");
        return;
    }

    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&ic));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO));
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(80));
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, s_hub_mac));

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(on_espnow_send));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_espnow_recv));

    esp_now_peer_info_t bcast = { 0 };
    memcpy(bcast.peer_addr, BROADCAST_MAC, 6);
    bcast.channel = 0; /* follow current tuned channel (5G 149 or 2G 1) */
    bcast.ifidx   = WIFI_IF_STA;
    bcast.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&bcast));

    ESP_LOGI(TAG, "Dual-band ESP-NOW hub up MAC=%02X:%02X:%02X:%02X:%02X:%02X (5G=ch%u, 2G=ch%u)",
             s_hub_mac[0], s_hub_mac[1], s_hub_mac[2],
             s_hub_mac[3], s_hub_mac[4], s_hub_mac[5],
             (unsigned)WN_ESPNOW_CHANNEL_5G, (unsigned)WN_ESPNOW_CHANNEL);

    /* Announce immediately on boot so P4 sees C5 + Hub online right away. */
    uart_send_line("HB,0,0,0,0\n");
    {
        char hub_line[96];
        snprintf(hub_line, sizeof(hub_line),
                 "HUB,0,0,0,%u,0,%02X%02X%02X%02X%02X%02X\n",
                 (unsigned)WN_ESPNOW_CHANNEL_5G,
                 s_hub_mac[0], s_hub_mac[1], s_hub_mac[2],
                 s_hub_mac[3], s_hub_mac[4], s_hub_mac[5]);
        uart_send_line(hub_line);
    }

    size_t   ch_idx       = 0;
    uint32_t sweep_aps    = 0;
    int64_t  last_hb_us   = esp_timer_get_time();
    bool     led_on       = false;

    for (;;) {
        /* 1. Scan one 5 GHz channel. */
        sweep_aps += scan_one_5g_channel(CHANNELS_5G[ch_idx]);
        ch_idx++;
        if (ch_idx >= NUM_CH_5G) {
            ch_idx = 0;
            s_wifi5_sweeps++;
            ESP_LOGI(TAG,
                     "5G sweep #%lu: %lu APs | espnow 5G(ch%u)=%lu 2G(ch%u)=%lu tx_fail=%lu rx=%lu fwd=%lu",
                     (unsigned long)s_wifi5_sweeps,
                     (unsigned long)sweep_aps,
                     (unsigned)WN_ESPNOW_CHANNEL_5G,
                     (unsigned long)s_tx_5g_ok,
                     (unsigned)WN_ESPNOW_CHANNEL,
                     (unsigned long)s_tx_2g_ok,
                     (unsigned long)s_tx_fail,
                     (unsigned long)s_espnow_rx_pkts,
                     (unsigned long)s_obs_forwarded);
            sweep_aps = 0;
            led_on = !led_on;
            gpio_set_level(XIAO_LED_GPIO, led_on ? 0 : 1);
        }

        /* 2. 5 GHz ESP-NOW hub window (Channel 149). */
        drain_espnow_window(WN_ESPNOW_CHANNEL_5G, 75U);

        /* 3. 2.4 GHz ESP-NOW hub window (Channel 1) for WROOM-32UE Node 1. */
        int64_t now_us = esp_timer_get_time();
        bool boost_2g = (s_last_2g_node_us > 0) &&
                        ((now_us - s_last_2g_node_us) < NODE_2G_BOOST_US);
        drain_espnow_window(WN_ESPNOW_CHANNEL, boost_2g ? 115U : 85U);

        /* 4. 1 Hz UART telemetry to P4. */
        now_us = esp_timer_get_time();
        if ((now_us - last_hb_us) >= 1000000LL) {
            last_hb_us = now_us;
            uint32_t up_s = (uint32_t)(now_us / 1000000LL);
            uint8_t  mask = compute_active_mask(now_us);
            char hb[128];
            snprintf(hb, sizeof(hb), "HB,%lu,%lu,0,0\n",
                     (unsigned long)up_s,
                     (unsigned long)s_wifi5_sweeps);
            uart_send_line(hb);

            snprintf(hb, sizeof(hb),
                     "HUB,%lu,%lu,%lu,%u,%u,%02X%02X%02X%02X%02X%02X\n",
                     (unsigned long)up_s,
                     (unsigned long)s_espnow_rx_pkts,
                     (unsigned long)s_obs_forwarded,
                     (unsigned)WN_ESPNOW_CHANNEL_5G,
                     (unsigned)mask,
                     s_hub_mac[0], s_hub_mac[1], s_hub_mac[2],
                     s_hub_mac[3], s_hub_mac[4], s_hub_mac[5]);
            uart_send_line(hb);
        }
    }
}
