/*
 * c6_hub.c — Dedicated onboard ESP32-C6 ESP-NOW Hub + SDIO uplink + SDIO OTA.
 *
 * Replaces the old 2.4 GHz scanner on the Waveshare ESP32-P4 onboard C6:
 *   - Parks the C6 2.4 GHz radio permanently on WN_ESPNOW_CHANNEL (ch 1).
 *   - Broadcasts WN_PKT_HUB_BEACON every 500 ms (and unicasts immediately on
 *     every NODE_HB) so external wireless nodes lock in < 5 ms.
 *   - Forwards decoded NODE_BATCH observations (C6_MSG_NODE_OBS) and NODE_HB
 *     telemetry (C6_MSG_NODE_HB) to the P4 over 4-bit high-speed SDIO (STREAM
 *     mode, C6 IOMUX: CMD=18, CLK=19, D0..D3=20..23).
 *   - Emits C6_MSG_HUB_HB every 1000 ms so the P4 displays hub health and
 *     active node count even before any external node powers on.
 *   - Listens for host->slave SDIO OTA commands (C6_CMD_OTA_BEGIN/CHUNK/END)
 *     into the inactive OTA slot so future C6 updates require zero wires.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/sdio_slave.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "node_proto.h"

static const char *TAG = "c6_hub";

#define C6_TX_BUF_COUNT  32
#define C6_TX_BUF_STRIDE 256
#define C6_RX_BUF_COUNT  8
#define C6_RX_BUF_SIZE   512
#define C6_RX_ACC_SIZE   1024

#define ESPNOW_Q_LEN     64
#define MAX_HUB_PEERS    12
#define NODE_ACTIVE_US   12000000LL

typedef struct {
    uint8_t  src_mac[6];
    int8_t   rssi;
    uint16_t len;
    uint8_t  data[WN_AIR_MAX_SIZE];
} espnow_rx_msg_t;

DMA_ATTR static uint8_t s_tx_pool[C6_TX_BUF_COUNT][C6_TX_BUF_STRIDE];
DMA_ATTR static uint8_t s_rx_pool[C6_RX_BUF_COUNT][C6_RX_BUF_SIZE];

static QueueHandle_t     s_tx_free_q;
static SemaphoreHandle_t s_sdio_mtx;
static QueueHandle_t     s_espnow_q;

static uint8_t  s_hub_mac[6];
static uint16_t s_sdio_seq;
static volatile uint32_t s_espnow_rx_pkts;
static volatile uint32_t s_obs_forwarded;
static volatile uint32_t s_sdio_drops;
static int64_t  s_node_last_us[WN_MAX_NODES + 1];

static const uint8_t BROADCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
static uint8_t s_peer_count;

/* OTA state (accessed only from sdio_rx_task) */
static esp_ota_handle_t       s_ota_handle;
static const esp_partition_t *s_ota_part;
static bool                   s_ota_active;
static uint32_t               s_ota_expected;
static uint32_t               s_ota_written;
static uint32_t               s_ota_crc_state;

/* ---- SDIO slave TX helper ----------------------------------------------- */

static void reclaim_sdio_tx_locked(void)
{
    void *arg = NULL;
    while (sdio_slave_send_get_finished(&arg, 0) == ESP_OK) {
        if (arg) {
            xQueueSend(s_tx_free_q, &arg, 0);
        }
    }
}

static bool sdio_send_bytes(const uint8_t *frame, size_t len)
{
    if (!frame || len == 0 || len > C6_TX_BUF_STRIDE || !s_sdio_mtx) {
        s_sdio_drops++;
        return false;
    }
    if (xSemaphoreTake(s_sdio_mtx, pdMS_TO_TICKS(50)) != pdTRUE) {
        s_sdio_drops++;
        return false;
    }

    reclaim_sdio_tx_locked();

    uint8_t *buf = NULL;
    if (xQueueReceive(s_tx_free_q, &buf, 0) != pdTRUE || !buf) {
        s_sdio_drops++;
        xSemaphoreGive(s_sdio_mtx);
        return false;
    }

    memcpy(buf, frame, len);
    esp_err_t err = sdio_slave_send_queue(buf, len, buf, 0);
    if (err != ESP_OK) {
        void *ret_ptr = buf;
        xQueueSend(s_tx_free_q, &ret_ptr, 0);
        s_sdio_drops++;
        xSemaphoreGive(s_sdio_mtx);
        return false;
    }

    xSemaphoreGive(s_sdio_mtx);
    return true;
}

static void send_ota_ack(uint8_t cmd, int8_t status, uint32_t offset)
{
    uint8_t frame[64];
    size_t n = c6_encode_ota_ack(frame, sizeof(frame), ++s_sdio_seq, cmd, status, offset);
    if (n > 0) (void)sdio_send_bytes(frame, n);
}

/* ---- SDIO host->slave OTA receiver -------------------------------------- */

static void handle_sdio_cmd(uint8_t type, const uint8_t *pl, uint16_t plen)
{
    if (type == C6_CMD_OTA_BEGIN && plen >= C6_OTA_BEGIN_PLEN) {
        uint32_t total = wn_get_u32(pl);
        if (s_ota_active) {
            esp_ota_abort(s_ota_handle);
            s_ota_active = false;
        }
        s_ota_part = esp_ota_get_next_update_partition(NULL);
        if (!s_ota_part || total == 0 || total > s_ota_part->size) {
            ESP_LOGE(TAG, "OTA begin invalid size=%lu", (unsigned long)total);
            send_ota_ack(C6_CMD_OTA_BEGIN, -1, 0);
            return;
        }
        esp_err_t err = esp_ota_begin(s_ota_part, total, &s_ota_handle);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_begin: %s", esp_err_to_name(err));
            send_ota_ack(C6_CMD_OTA_BEGIN, -2, 0);
            return;
        }
        s_ota_active = true;
        s_ota_expected = total;
        s_ota_written = 0;
        s_ota_crc_state = 0xFFFFFFFFU;
        ESP_LOGI(TAG, "SDIO OTA begin: %lu bytes -> %s",
                 (unsigned long)total, s_ota_part->label);
        send_ota_ack(C6_CMD_OTA_BEGIN, 0, 0);
        return;
    }

    if (type == C6_CMD_OTA_CHUNK && plen > 4) {
        if (!s_ota_active) {
            send_ota_ack(C6_CMD_OTA_CHUNK, -1, 0);
            return;
        }
        uint32_t off = wn_get_u32(pl);
        const uint8_t *data = pl + 4;
        uint16_t dlen = plen - 4;
        if (off != s_ota_written) {
            send_ota_ack(C6_CMD_OTA_CHUNK, -2, s_ota_written);
            return;
        }
        esp_err_t err = esp_ota_write(s_ota_handle, data, dlen);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_write @ %lu: %s", (unsigned long)off, esp_err_to_name(err));
            esp_ota_abort(s_ota_handle);
            s_ota_active = false;
            send_ota_ack(C6_CMD_OTA_CHUNK, -3, s_ota_written);
            return;
        }
        s_ota_crc_state = wn_crc32_update(s_ota_crc_state, data, dlen);
        s_ota_written += dlen;
        send_ota_ack(C6_CMD_OTA_CHUNK, 0, s_ota_written);
        return;
    }

    if (type == C6_CMD_OTA_END && plen >= C6_OTA_END_PLEN) {
        if (!s_ota_active) {
            send_ota_ack(C6_CMD_OTA_END, -1, 0);
            return;
        }
        uint32_t total = wn_get_u32(pl);
        uint32_t want_crc = wn_get_u32(pl + 4);
        uint32_t got_crc = ~s_ota_crc_state;
        if (total != s_ota_written || want_crc != got_crc) {
            ESP_LOGE(TAG, "OTA mismatch len=%lu/%lu crc=%08lx/%08lx",
                     (unsigned long)s_ota_written, (unsigned long)total,
                     (unsigned long)got_crc, (unsigned long)want_crc);
            esp_ota_abort(s_ota_handle);
            s_ota_active = false;
            send_ota_ack(C6_CMD_OTA_END, -2, s_ota_written);
            return;
        }
        esp_err_t err = esp_ota_end(s_ota_handle);
        s_ota_active = false;
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_end: %s", esp_err_to_name(err));
            send_ota_ack(C6_CMD_OTA_END, -3, s_ota_written);
            return;
        }
        err = esp_ota_set_boot_partition(s_ota_part);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_set_boot_partition: %s", esp_err_to_name(err));
            send_ota_ack(C6_CMD_OTA_END, -4, s_ota_written);
            return;
        }
        ESP_LOGI(TAG, "SDIO OTA OK (%lu B) — rebooting into %s",
                 (unsigned long)s_ota_written, s_ota_part->label);
        send_ota_ack(C6_CMD_OTA_END, 0, s_ota_written);
        vTaskDelay(pdMS_TO_TICKS(250));
        esp_restart();
    }
}

static size_t drain_rx_acc(uint8_t *acc, size_t len)
{
    while (len >= 2) {
        if (acc[0] != C6_MAGIC0 || acc[1] != C6_MAGIC1) {
            size_t sync = 1;
            while (sync + 1 < len && !(acc[sync] == C6_MAGIC0 && acc[sync + 1] == C6_MAGIC1)) {
                sync++;
            }
            if (sync + 1 < len) {
                memmove(acc, acc + sync, len - sync);
                len -= sync;
            } else if (acc[len - 1] == C6_MAGIC0) {
                acc[0] = C6_MAGIC0;
                return 1;
            } else {
                return 0;
            }
        }

        if (len < C6_HDR_LEN) break;

        uint8_t  ver  = acc[2];
        uint8_t  type = acc[3];
        uint16_t plen = wn_get_u16(acc + 8);
        if (ver != C6_PROTO_VER || plen > C6_MAX_PAYLOAD) {
            memmove(acc, acc + 2, len - 2);
            len -= 2;
            continue;
        }

        size_t total = C6_HDR_LEN + (size_t)plen + C6_CRC_LEN;
        if (len < total) break;

        uint32_t want = wn_get_u32(acc + C6_HDR_LEN + plen);
        uint32_t got  = wn_crc32(acc, C6_HDR_LEN + plen);
        if (want == got) {
            handle_sdio_cmd(type, acc + C6_HDR_LEN, plen);
            memmove(acc, acc + total, len - total);
            len -= total;
        } else {
            memmove(acc, acc + 2, len - 2);
            len -= 2;
        }
    }
    return len;
}

static void sdio_rx_task(void *arg)
{
    (void)arg;
    static uint8_t acc[C6_RX_ACC_SIZE];
    size_t acc_len = 0;

    for (;;) {
        sdio_slave_buf_handle_t h = NULL;
        size_t rx_len = 0;
        if (sdio_slave_recv_packet(&h, pdMS_TO_TICKS(100)) == ESP_OK && h) {
            uint8_t *ptr = sdio_slave_recv_get_buf(h, &rx_len);
            size_t off = 0;
            while (ptr && off < rx_len) {
                size_t space = sizeof(acc) - acc_len;
                if (space == 0) {
                    memmove(acc, acc + 1, acc_len - 1);
                    acc_len--;
                    space = 1;
                }
                size_t chunk = (rx_len - off) < space ? (rx_len - off) : space;
                memcpy(acc + acc_len, ptr + off, chunk);
                acc_len += chunk;
                off += chunk;
                acc_len = drain_rx_acc(acc, acc_len);
            }
            sdio_slave_recv_load_buf(h);
        }

        if (xSemaphoreTake(s_sdio_mtx, pdMS_TO_TICKS(10)) == pdTRUE) {
            reclaim_sdio_tx_locked();
            xSemaphoreGive(s_sdio_mtx);
        }
    }
}

/* ---- ESP-NOW hub -------------------------------------------------------- */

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
    peer.channel = WN_ESPNOW_CHANNEL;
    peer.ifidx   = WIFI_IF_STA;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) == ESP_OK) {
        s_peer_count++;
        ESP_LOGI(TAG, "Added ESP-NOW peer %02X:%02X:%02X:%02X:%02X:%02X (%u/%u)",
                 mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                 (unsigned)s_peer_count, (unsigned)MAX_HUB_PEERS);
    }
}

static void send_hub_beacon(const uint8_t dst_mac[6], int64_t now_us)
{
    wn_hub_beacon_t b = {
        .hub_channel       = WN_ESPNOW_CHANNEL,
        .active_nodes_mask = compute_active_mask(now_us),
        .flags             = 0,
        .hub_uptime_s      = (uint32_t)(now_us / 1000000LL),
        .hub_rx_pkts       = s_espnow_rx_pkts,
    };
    uint8_t pkt[WN_AIR_BEACON_SIZE];
    size_t n = wn_air_encode_beacon(pkt, &b);
    (void)esp_now_send(dst_mac, pkt, n);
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
    msg.rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : -100;
    msg.len  = (uint16_t)data_len;
    memcpy(msg.data, data, (size_t)data_len);
    (void)xQueueSend(s_espnow_q, &msg, 0);
}

static void hub_worker_task(void *arg)
{
    (void)arg;
    espnow_rx_msg_t msg;
    uint8_t frame[C6_TX_BUF_STRIDE];
    int64_t last_bcn_us = 0;
    int64_t last_hb_us  = 0;

    for (;;) {
        bool got = (xQueueReceive(s_espnow_q, &msg, pdMS_TO_TICKS(50)) == pdTRUE);
        int64_t now_us = esp_timer_get_time();

        if (got) {
            uint8_t ptype = msg.data[3];
            if (ptype == WN_PKT_NODE_BATCH) {
                wn_node_batch_t batch;
                if (wn_air_decode_batch(msg.data, msg.len, &batch) &&
                    batch.node_id >= 1 && batch.node_id <= WN_MAX_NODES) {
                    s_espnow_rx_pkts++;
                    s_node_last_us[batch.node_id] = now_us;
                    ensure_peer(msg.src_mac);

                    for (uint8_t i = 0; i < batch.count; i++) {
                        const wn_obs_item_t *it = &batch.items[i];
                        c6_node_obs_t obs = {
                            .node_id   = batch.node_id,
                            .link_rssi = msg.rssi,
                            .kind      = it->kind,
                            .auth      = it->auth,
                            .channel   = it->channel,
                            .obs_rssi  = it->rssi,
                            .obs_flags = it->obs_flags,
                            .name_len  = it->name_len,
                        };
                        memcpy(obs.addr, it->addr, 6);
                        if (it->name_len > 0) memcpy(obs.name, it->name, it->name_len);
                        obs.name[it->name_len] = '\0';

                        size_t n = c6_encode_node_obs(frame, sizeof(frame), ++s_sdio_seq, &obs);
                        if (n > 0 && sdio_send_bytes(frame, n)) {
                            s_obs_forwarded++;
                        }
                    }
                }
            } else if (ptype == WN_PKT_NODE_HB) {
                wn_node_hb_t nhb;
                if (wn_air_decode_hb(msg.data, msg.len, &nhb) &&
                    nhb.node_id >= 1 && nhb.node_id <= WN_MAX_NODES) {
                    s_espnow_rx_pkts++;
                    s_node_last_us[nhb.node_id] = now_us;
                    ensure_peer(msg.src_mac);

                    c6_node_hb_t out_hb = {
                        .node_id    = nhb.node_id,
                        .link_rssi  = msg.rssi,
                        .cur_ch     = nhb.cur_ch,
                        .node_flags = 0,
                        .uptime_s   = nhb.uptime_s,
                        .wifi_aps   = nhb.wifi_aps,
                        .ble_devs   = nhb.ble_devs,
                        .sweeps     = nhb.sweeps,
                        .tx_pkts    = nhb.tx_pkts,
                        .drops      = nhb.drops,
                    };
                    memcpy(out_hb.node_mac, nhb.node_mac, 6);
                    size_t n = c6_encode_node_hb(frame, sizeof(frame), ++s_sdio_seq, &out_hb);
                    if (n > 0) (void)sdio_send_bytes(frame, n);

                    /* Immediate unicast beacon reply lets nodes lock in < 5 ms */
                    send_hub_beacon(msg.src_mac, now_us);
                }
            }
        }

        if ((now_us - last_bcn_us) >= 500000LL) {
            last_bcn_us = now_us;
            send_hub_beacon(BROADCAST_MAC, now_us);
        }

        if ((now_us - last_hb_us) >= 1000000LL) {
            last_hb_us = now_us;
            uint8_t mask = compute_active_mask(now_us);
            c6_hub_hb_t hb = {
                .uptime_s          = (uint32_t)(now_us / 1000000LL),
                .espnow_rx_pkts    = s_espnow_rx_pkts,
                .obs_forwarded     = s_obs_forwarded,
                .sdio_drops        = s_sdio_drops,
                .hub_channel       = WN_ESPNOW_CHANNEL,
                .active_nodes_mask = mask,
            };
            memcpy(hb.hub_mac, s_hub_mac, 6);
            size_t n = c6_encode_hub_hb(frame, sizeof(frame), ++s_sdio_seq, &hb);
            if (n > 0) (void)sdio_send_bytes(frame, n);
        }
    }
}

/* ---- Bring-up ----------------------------------------------------------- */

static void init_sdio_slave(void)
{
    s_sdio_mtx  = xSemaphoreCreateMutex();
    s_tx_free_q = xQueueCreate(C6_TX_BUF_COUNT, sizeof(uint8_t *));
    assert(s_sdio_mtx && s_tx_free_q);

    for (int i = 0; i < C6_TX_BUF_COUNT; i++) {
        uint8_t *p = s_tx_pool[i];
        xQueueSend(s_tx_free_q, &p, 0);
    }

    sdio_slave_config_t cfg = {
        .timing           = SDIO_SLAVE_TIMING_PSEND_PSAMPLE,
        .sending_mode     = SDIO_SLAVE_SEND_STREAM,
        .send_queue_size  = C6_TX_BUF_COUNT,
        .recv_buffer_size = C6_RX_BUF_SIZE,
        .event_cb         = NULL,
        .flags            = SDIO_SLAVE_FLAG_HIGH_SPEED,
    };
    ESP_ERROR_CHECK(sdio_slave_initialize(&cfg));

    for (int i = 0; i < C6_RX_BUF_COUNT; i++) {
        sdio_slave_buf_handle_t h = sdio_slave_recv_register_buf(s_rx_pool[i]);
        assert(h != NULL);
        ESP_ERROR_CHECK(sdio_slave_recv_load_buf(h));
    }

    sdio_slave_set_host_intena(SDIO_SLAVE_HOSTINT_SEND_NEW_PACKET | SDIO_SLAVE_HOSTINT_BIT0);
    ESP_ERROR_CHECK(sdio_slave_start());
    xTaskCreate(sdio_rx_task, "sdio_rx", 6144, NULL, 4, NULL);
    ESP_LOGI(TAG, "SDIO slave up (STREAM, PSEND_PSAMPLE, high-speed)");
}

static void init_espnow_hub(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&ic));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(WN_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(80));
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, s_hub_mac));

    s_espnow_q = xQueueCreate(ESPNOW_Q_LEN, sizeof(espnow_rx_msg_t));
    assert(s_espnow_q != NULL);

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_espnow_recv));

    esp_now_peer_info_t bcast = { 0 };
    memcpy(bcast.peer_addr, BROADCAST_MAC, 6);
    bcast.channel = WN_ESPNOW_CHANNEL;
    bcast.ifidx   = WIFI_IF_STA;
    bcast.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&bcast));

    ESP_LOGI(TAG, "ESP-NOW hub up on ch %u MAC %02X:%02X:%02X:%02X:%02X:%02X",
             (unsigned)WN_ESPNOW_CHANNEL,
             s_hub_mac[0], s_hub_mac[1], s_hub_mac[2],
             s_hub_mac[3], s_hub_mac[4], s_hub_mac[5]);
}

void app_main(void)
{
    ESP_LOGI(TAG, "c6_hub starting (dedicated ESP-NOW hub + SDIO OTA)");
    init_sdio_slave();
    init_espnow_hub();
    xTaskCreate(hub_worker_task, "hub_work", 6144, NULL, 5, NULL);
}
