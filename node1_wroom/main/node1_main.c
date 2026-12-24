/*
 * node1_main.c — External Node 1 firmware for Lonely Binary ESP32-WROOM-32UE
 * Gold Edition (external u.FL antenna, WS2812 RGB LED on GPIO2).
 *
 * Scans 2.4 GHz Wi-Fi (channels 1..13) + passive BLE 4.2, deduplicates and
 * rate-limits sightings in a local cache, and reports packed ESP-NOW batches
 * + heartbeats to the onboard ESP32-C6 hub on WN_ESPNOW_CHANNEL (ch 1).
 *
 * Strictly single-task radio coordinator: never calls esp_wifi_scan_start()
 * concurrently with esp_now_send(). Parks back on ch 1 before every flush,
 * heartbeat reply window, and BLE sweep so HUB_BEACON frames are caught.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"

#include "node_proto.h"

#ifndef WN_NODE_ID
#define WN_NODE_ID 1U
#endif

static const char *TAG = "node1";

#define WS2812_GPIO        GPIO_NUM_2
#define RMT_RES_HZ         10000000U /* 10 MHz -> 100 ns/tick */

#define OBS_CACHE_SIZE     256U
#define OBS_Q_LEN          96U
#define SCAN_REC_MAX       32U
#define REFRESH_MS         5000U
#define BLE_WINDOW_MS      650U
#define HUB_TIMEOUT_US     5000000LL
#define MAX_UNICAST_FAILS  12U

static const uint8_t CHANNELS_2G[] = {
    1, 6, 11, 2, 7, 3, 8, 4, 9, 5, 10
};
#define NUM_CH_2G (sizeof(CHANNELS_2G) / sizeof(CHANNELS_2G[0]))

static const uint8_t BROADCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

/* ---- WS2812 status LED (RMT bytes encoder, low brightness) -------------- */

static rmt_channel_handle_t s_led_chan;
static rmt_encoder_handle_t s_led_enc;

static void ws2812_init(void)
{
    rmt_tx_channel_config_t tx_cfg = {
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .gpio_num          = WS2812_GPIO,
        .mem_block_symbols = 64,
        .resolution_hz     = RMT_RES_HZ,
        .trans_queue_depth = 2,
    };
    if (rmt_new_tx_channel(&tx_cfg, &s_led_chan) != ESP_OK) {
        ESP_LOGW(TAG, "WS2812 RMT init failed");
        s_led_chan = NULL;
        return;
    }

    rmt_bytes_encoder_config_t bcfg = {
        .bit0 = { .level0 = 1, .duration0 = 4, .level1 = 0, .duration1 = 8 },
        .bit1 = { .level0 = 1, .duration0 = 8, .level1 = 0, .duration1 = 4 },
        .flags = { .msb_first = 1 },
    };
    if (rmt_new_bytes_encoder(&bcfg, &s_led_enc) != ESP_OK) {
        ESP_LOGW(TAG, "WS2812 encoder init failed");
        s_led_enc = NULL;
        return;
    }
    (void)rmt_enable(s_led_chan);
}

static void ws2812_set(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_led_chan || !s_led_enc) return;
    uint8_t grb[3] = { g, r, b };
    rmt_transmit_config_t tcfg = { .loop_count = 0 };
    (void)rmt_transmit(s_led_chan, s_led_enc, grb, sizeof(grb), &tcfg);
}

/* ---- Local dedup/rate-limit cache & queue ------------------------------- */

typedef struct {
    bool     used;
    uint8_t  kind;
    uint8_t  addr[6];
    int8_t   last_rssi;
    uint8_t  name_len;
    char     name[32];
    uint32_t last_emit_ms;
} cache_entry_t;

static cache_entry_t     s_cache[OBS_CACHE_SIZE];
static SemaphoreHandle_t s_cache_mtx;
static QueueHandle_t     s_obs_q;
static SemaphoreHandle_t s_tx_done_sem;
static SemaphoreHandle_t s_ble_sync_sem;
static volatile bool     s_ble_ready;

static uint8_t  s_node_mac[6];
static uint8_t  s_hub_mac[6];
static volatile bool    s_hub_locked;
static volatile int64_t s_hub_last_us;
static volatile uint8_t s_unicast_fails;
static volatile uint8_t s_last_tx_ok;
static volatile uint8_t s_cur_ch = WN_ESPNOW_CHANNEL;

static uint16_t s_seq;
static uint32_t s_wifi_aps;
static uint32_t s_ble_devs;
static uint32_t s_sweeps;
static uint32_t s_tx_pkts;
static uint32_t s_drops;
static int64_t  s_led_pulse_until_us;
static uint8_t  s_pulse_r, s_pulse_g, s_pulse_b;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000LL);
}

static bool cache_should_emit(uint8_t kind, const uint8_t addr[6], int8_t rssi,
                              const char *name, uint8_t name_len, bool *is_brand_new)
{
    *is_brand_new = false;
    if (!s_cache_mtx || xSemaphoreTake(s_cache_mtx, pdMS_TO_TICKS(10)) != pdTRUE) {
        return true;
    }

    uint32_t t = now_ms();
    int free_idx = -1;
    int oldest_idx = 0;
    uint32_t oldest_t = UINT32_MAX;

    for (int i = 0; i < (int)OBS_CACHE_SIZE; i++) {
        cache_entry_t *e = &s_cache[i];
        if (!e->used) {
            if (free_idx < 0) free_idx = i;
            continue;
        }
        if (e->kind == kind && memcmp(e->addr, addr, 6) == 0) {
            bool name_new = (name_len > 0 && (e->name_len != name_len ||
                                              memcmp(e->name, name, name_len) != 0));
            int diff = (int)rssi - (int)e->last_rssi;
            if (diff < 0) diff = -diff;
            bool emit = name_new || (diff >= 3) || ((t - e->last_emit_ms) >= REFRESH_MS);
            if (emit) {
                e->last_rssi = rssi;
                e->last_emit_ms = t;
                if (name_len > 0) {
                    e->name_len = name_len > 32 ? 32 : name_len;
                    memcpy(e->name, name, e->name_len);
                }
            }
            xSemaphoreGive(s_cache_mtx);
            return emit;
        }
        if (e->last_emit_ms < oldest_t) {
            oldest_t = e->last_emit_ms;
            oldest_idx = i;
        }
    }

    int idx = (free_idx >= 0) ? free_idx : oldest_idx;
    cache_entry_t *e = &s_cache[idx];
    memset(e, 0, sizeof(*e));
    e->used = true;
    e->kind = kind;
    memcpy(e->addr, addr, 6);
    e->last_rssi = rssi;
    e->last_emit_ms = t;
    e->name_len = name_len > 32 ? 32 : name_len;
    if (e->name_len > 0 && name) memcpy(e->name, name, e->name_len);
    *is_brand_new = true;
    xSemaphoreGive(s_cache_mtx);
    return true;
}

static void enqueue_obs(const wn_obs_item_t *it)
{
    if (xQueueSend(s_obs_q, it, 0) == pdTRUE) return;
    wn_obs_item_t victim;
    if (xQueueReceive(s_obs_q, &victim, 0) == pdTRUE) {
        s_drops++;
        if (xQueueSend(s_obs_q, it, 0) == pdTRUE) return;
    }
    s_drops++;
}

static void sanitize_name(const uint8_t *src, size_t max_in, char out[33], uint8_t *out_len)
{
    uint8_t n = 0;
    for (size_t i = 0; i < max_in && i < 32 && src[i] != '\0'; i++) {
        uint8_t c = src[i];
        out[n++] = (c < 0x20 || c >= 0x7F || c == ',') ? ' ' : (char)c;
    }
    out[n] = '\0';
    *out_len = n;
}

/* ---- ESP-NOW callbacks -------------------------------------------------- */

static void on_espnow_send(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
    (void)tx_info;
    s_last_tx_ok = (status == ESP_NOW_SEND_SUCCESS) ? 1 : 0;
    if (s_tx_done_sem) xSemaphoreGive(s_tx_done_sem);
}

static void on_espnow_recv(const esp_now_recv_info_t *info, const uint8_t *data, int data_len)
{
    if (!info || !info->src_addr || !data || data_len < (int)WN_AIR_BEACON_SIZE) return;
    wn_hub_beacon_t b;
    if (!wn_air_decode_beacon(data, (size_t)data_len, &b)) return;

    s_hub_last_us = esp_timer_get_time();
    s_unicast_fails = 0;
    if (!s_hub_locked || memcmp(s_hub_mac, info->src_addr, 6) != 0) {
        memcpy(s_hub_mac, info->src_addr, 6);
        if (!esp_now_is_peer_exist(s_hub_mac)) {
            esp_now_peer_info_t peer = { 0 };
            memcpy(peer.peer_addr, s_hub_mac, 6);
            peer.channel = WN_ESPNOW_CHANNEL;
            peer.ifidx   = WIFI_IF_STA;
            peer.encrypt = false;
            (void)esp_now_add_peer(&peer);
        }
        s_hub_locked = true;
        ESP_LOGI(TAG, "Locked to 2G hub %02X:%02X:%02X:%02X:%02X:%02X (ch %u)",
                 s_hub_mac[0], s_hub_mac[1], s_hub_mac[2],
                 s_hub_mac[3], s_hub_mac[4], s_hub_mac[5],
                 (unsigned)b.hub_channel);
    }
}

static bool espnow_send_sync(const uint8_t *pkt, size_t len)
{
    const uint8_t *dst = s_hub_locked ? s_hub_mac : BROADCAST_MAC;
    (void)xSemaphoreTake(s_tx_done_sem, 0);
    s_last_tx_ok = 0;
    esp_err_t err = esp_now_send(dst, pkt, len);
    if (err != ESP_OK) {
        return false;
    }
    (void)xSemaphoreTake(s_tx_done_sem, pdMS_TO_TICKS(25));
    s_tx_pkts++;

    if (s_hub_locked) {
        if (s_last_tx_ok) {
            s_unicast_fails = 0;
        } else if (++s_unicast_fails >= MAX_UNICAST_FAILS) {
            ESP_LOGW(TAG, "Unicast failed %u times — re-discovering 2G hub",
                     (unsigned)s_unicast_fails);
            s_hub_locked = false;
            s_unicast_fails = 0;
        }
    }
    return true;
}

static void pulse_led(uint8_t r, uint8_t g, uint8_t b, int ms)
{
    s_pulse_r = r; s_pulse_g = g; s_pulse_b = b;
    s_led_pulse_until_us = esp_timer_get_time() + (int64_t)ms * 1000LL;
    ws2812_set(r, g, b);
}

static void update_status_led(int64_t now_us)
{
    if (now_us < s_led_pulse_until_us) {
        ws2812_set(s_pulse_r, s_pulse_g, s_pulse_b);
        return;
    }
    bool linked = (s_hub_last_us > 0) && ((now_us - s_hub_last_us) < HUB_TIMEOUT_US);
    uint32_t phase = (uint32_t)((now_us / 1000LL) % 1000LL);
    if (linked) {
        if (phase < 120) ws2812_set(0, 22, 0);
        else             ws2812_set(0, 3, 0);
    } else {
        if (phase < 180) ws2812_set(24, 10, 0);
        else             ws2812_set(4, 0, 0);
    }
}

static void flush_obs_on_hub_ch(void)
{
    (void)esp_wifi_set_channel(WN_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    s_cur_ch = WN_ESPNOW_CHANNEL;

    uint8_t pkt[WN_AIR_MAX_SIZE];
    for (int b = 0; b < 8; b++) {
        wn_node_batch_t batch = {
            .node_id  = WN_NODE_ID,
            .seq      = ++s_seq,
            .uptime_s = (uint32_t)(esp_timer_get_time() / 1000000LL),
        };
        bool saw_wifi = false, saw_ble = false;
        while (batch.count < WN_AIR_BATCH_MAX &&
               xQueueReceive(s_obs_q, &batch.items[batch.count], 0) == pdTRUE) {
            if (batch.items[batch.count].kind == WN_OBS_BLE) saw_ble = true;
            else                                             saw_wifi = true;
            batch.count++;
        }
        if (batch.count == 0) break;

        size_t n = wn_air_encode_batch(pkt, &batch);
        if (n > 0) {
            (void)espnow_send_sync(pkt, n);
            if (saw_ble && !saw_wifi) pulse_led(22, 0, 22, 35);
            else                      pulse_led(0, 18, 24, 25);
        }
    }
}

static void send_node_hb(void)
{
    wn_node_hb_t hb = {
        .node_id  = WN_NODE_ID,
        .cur_ch   = s_cur_ch,
        .seq      = ++s_seq,
        .uptime_s = (uint32_t)(esp_timer_get_time() / 1000000LL),
        .wifi_aps = s_wifi_aps,
        .ble_devs = s_ble_devs,
        .sweeps   = s_sweeps,
        .tx_pkts  = s_tx_pkts,
        .drops    = s_drops,
    };
    memcpy(hb.node_mac, s_node_mac, 6);
    uint8_t pkt[WN_AIR_HB_SIZE];
    size_t n = wn_air_encode_hb(pkt, &hb);
    if (n > 0) {
        (void)espnow_send_sync(pkt, n);
    }
}

/* ---- Passive NimBLE 4.2 observer ---------------------------------------- */

static const char *surv_ble_uuid16(uint16_t u)
{
    if (u >= 0x3100U && u <= 0x35FFU) return "Flock Raven";
    if (u == 0xFC81U) return "Axon Bodycam";
    if (u == 0xFE6BU || u == 0xFE6CU) return "Axon Signal";
    return NULL;
}

static const char *surv_ble_uuid128(const uint8_t u[16])
{
    static const uint8_t k_flock128[16] = {
        0x6F, 0x2E, 0x17, 0xDF, 0x14, 0x18, 0xE5, 0x9F,
        0xA8, 0x46, 0x32, 0x95, 0x38, 0xBB, 0xCC, 0xE8
    };
    if (memcmp(u, k_flock128, 16) == 0) return "Flock ALPR BLE";
    uint16_t s16 = (uint16_t)u[12] | ((uint16_t)u[13] << 8);
    uint16_t h16 = (uint16_t)u[14] | ((uint16_t)u[15] << 8);
    if (h16 == 0x0000U) return surv_ble_uuid16(s16);
    return NULL;
}

static void name_from_adv(const uint8_t *data, uint8_t len, char out[33], uint8_t *out_len)
{
    out[0] = '\0';
    *out_len = 0;
    const char *surv_fb = NULL;
    int i = 0;
    while (i + 1 < len) {
        uint8_t flen = data[i];
        if (flen == 0 || i + 1 + flen > len) break;
        uint8_t type = data[i + 1];
        const uint8_t *val = &data[i + 2];
        uint8_t vlen = flen - 1;
        if ((type == 0x08 || type == 0x09) && vlen > 0) {
            sanitize_name(val, vlen, out, out_len);
            if (*out_len == 10) {
                bool digits = true;
                for (int k = 0; k < 10; k++) {
                    if (out[k] < '0' || out[k] > '9') { digits = false; break; }
                }
                if (digits) {
                    char tmp[33];
                    snprintf(tmp, sizeof(tmp), "Penguin-%.10s", out);
                    snprintf(out, 33, "%s", tmp);
                    *out_len = (uint8_t)strlen(out);
                }
            }
        } else if (type == 0x02 || type == 0x03) {
            for (uint8_t j = 0; j + 1 < vlen && !surv_fb; j += 2) {
                surv_fb = surv_ble_uuid16((uint16_t)val[j] | ((uint16_t)val[j + 1] << 8));
            }
        } else if (type == 0x16 && vlen >= 2 && !surv_fb) {
            surv_fb = surv_ble_uuid16((uint16_t)val[0] | ((uint16_t)val[1] << 8));
        } else if ((type == 0x06 || type == 0x07) && !surv_fb) {
            for (uint8_t j = 0; j + 15 < vlen && !surv_fb; j += 16) {
                surv_fb = surv_ble_uuid128(&val[j]);
            }
        } else if (type == 0x21 && vlen >= 16 && !surv_fb) {
            surv_fb = surv_ble_uuid128(val);
        } else if (type == 0xFF && vlen >= 2 && !surv_fb) {
            uint16_t cid = (uint16_t)val[0] | ((uint16_t)val[1] << 8);
            if (cid == 0x034DU || cid == 0x0261U) surv_fb = "Axon Signal";
            else if (cid == 0x09C8U)              surv_fb = "Flock Penguin";
        }
        i += 1 + flen;
    }
    if (surv_fb && *out_len == 0) {
        snprintf(out, 33, "%s", surv_fb);
        *out_len = (uint8_t)strlen(out);
    }
}

static int ble_gap_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    if (event->type != BLE_GAP_EVENT_DISC) return 0;

    wn_obs_item_t it = {
        .kind = WN_OBS_BLE,
        .rssi = event->disc.rssi,
    };
    for (int i = 0; i < 6; i++) {
        it.addr[i] = event->disc.addr.val[5 - i];
    }
    if (event->disc.data && event->disc.length_data > 0) {
        name_from_adv(event->disc.data, event->disc.length_data, it.name, &it.name_len);
    }

    bool is_new = false;
    if (cache_should_emit(WN_OBS_BLE, it.addr, it.rssi, it.name, it.name_len, &is_new)) {
        if (is_new) s_ble_devs++;
        enqueue_obs(&it);
    }
    return 0;
}

static void ble_on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    s_ble_ready = true;
    if (s_ble_sync_sem) xSemaphoreGive(s_ble_sync_sem);
}

static void ble_on_reset(int reason)
{
    ESP_LOGW(TAG, "BLE reset reason=%d", reason);
}

static void ble_host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void run_ble_window(void)
{
    if (!s_ble_ready) return;
    uint8_t own_addr_type = 0;
    if (ble_hs_id_infer_auto(0, &own_addr_type) != 0) return;

    struct ble_gap_disc_params p = {
        .itvl = 0,
        .window = 0,
        .filter_policy = 0,
        .limited = 0,
        .passive = 1,
        .filter_duplicates = 1,
    };
    if (ble_gap_disc(own_addr_type, BLE_WINDOW_MS, &p, ble_gap_cb, NULL) != 0) {
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(BLE_WINDOW_MS));
    (void)ble_gap_disc_cancel();
    vTaskDelay(pdMS_TO_TICKS(20));
}

/* ---- Main single-task radio coordinator --------------------------------- */

void app_main(void)
{
    ESP_LOGI(TAG, "Node %u (ESP32-WROOM-32UE) starting", (unsigned)WN_NODE_ID);
    ws2812_init();
    ws2812_set(24, 12, 0);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    s_cache_mtx    = xSemaphoreCreateMutex();
    s_obs_q        = xQueueCreate(OBS_Q_LEN, sizeof(wn_obs_item_t));
    s_tx_done_sem  = xSemaphoreCreateBinary();
    s_ble_sync_sem = xSemaphoreCreateBinary();
    assert(s_cache_mtx && s_obs_q && s_tx_done_sem && s_ble_sync_sem);

    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&ic));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(WN_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(80));
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, s_node_mac));

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(on_espnow_send));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_espnow_recv));

    esp_now_peer_info_t bcast = { 0 };
    memcpy(bcast.peer_addr, BROADCAST_MAC, 6);
    bcast.channel = WN_ESPNOW_CHANNEL;
    bcast.ifidx   = WIFI_IF_STA;
    bcast.encrypt = false;
    ESP_ERROR_CHECK(esp_now_add_peer(&bcast));

    if (nimble_port_init() == ESP_OK) {
        ble_hs_cfg.sync_cb  = ble_on_sync;
        ble_hs_cfg.reset_cb = ble_on_reset;
        nimble_port_freertos_init(ble_host_task);
        if (xSemaphoreTake(s_ble_sync_sem, pdMS_TO_TICKS(5000)) != pdTRUE) {
            ESP_LOGW(TAG, "BLE sync timeout");
        }
    } else {
        ESP_LOGW(TAG, "nimble_port_init failed; BLE disabled");
    }

    ESP_LOGI(TAG, "Node %u ready MAC=%02X:%02X:%02X:%02X:%02X:%02X ESP-NOW ch=%u heap=%luB",
             (unsigned)WN_NODE_ID,
             s_node_mac[0], s_node_mac[1], s_node_mac[2],
             s_node_mac[3], s_node_mac[4], s_node_mac[5],
             (unsigned)WN_ESPNOW_CHANNEL,
             (unsigned long)esp_get_free_heap_size());

    wifi_ap_record_t recs[SCAN_REC_MAX];
    size_t ch_idx = 0;
    int64_t last_hb_us = 0;
    int64_t last_log_us = 0;

    for (;;) {
        /* 1. Scan a slice of 2 channels sequentially. */
        for (int k = 0; k < 2; k++) {
            uint8_t ch = CHANNELS_2G[ch_idx];
            s_cur_ch = ch;
            wifi_scan_config_t sc = {
                .ssid = NULL,
                .bssid = NULL,
                .channel = ch,
                .show_hidden = true,
                .scan_type = WIFI_SCAN_TYPE_ACTIVE,
                .scan_time.active = { .min = 50, .max = 95 },
            };
            if (esp_wifi_scan_start(&sc, true) == ESP_OK) {
                uint16_t num = SCAN_REC_MAX;
                if (esp_wifi_scan_get_ap_records(&num, recs) == ESP_OK) {
                    for (uint16_t i = 0; i < num; i++) {
                        const wifi_ap_record_t *r = &recs[i];
                        wn_obs_item_t it = {
                            .kind      = WN_OBS_WIFI,
                            .auth      = (uint8_t)r->authmode,
                            .channel   = r->primary,
                            .rssi      = r->rssi,
                            .obs_flags = (r->ssid[0] == '\0') ? WN_OBS_FLAG_HIDDEN : 0,
                        };
                        memcpy(it.addr, r->bssid, 6);
                        sanitize_name(r->ssid, 32, it.name, &it.name_len);
                        bool is_new = false;
                        if (cache_should_emit(WN_OBS_WIFI, it.addr, it.rssi,
                                              it.name, it.name_len, &is_new)) {
                            if (is_new) s_wifi_aps++;
                            enqueue_obs(&it);
                        }
                    }
                }
            }

            ch_idx++;
            if (ch_idx >= NUM_CH_2G) {
                ch_idx = 0;
                s_sweeps++;
                /* Park on hub channel for BLE window so HUB_BEACON is caught. */
                (void)esp_wifi_set_channel(WN_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
                s_cur_ch = WN_ESPNOW_CHANNEL;
                flush_obs_on_hub_ch();
                run_ble_window();
            }
        }

        /* 2. Park back on channel 1 and flush queued observations. */
        flush_obs_on_hub_ch();

        /* 3. Periodic heartbeat + 25 ms dwell for instant hub beacon reply. */
        int64_t now_us = esp_timer_get_time();
        if ((now_us - last_hb_us) >= 1000000LL) {
            last_hb_us = now_us;
            send_node_hb();
            vTaskDelay(pdMS_TO_TICKS(25));
        }

        update_status_led(esp_timer_get_time());

        if ((now_us - last_log_us) >= 5000000LL) {
            last_log_us = now_us;
            bool linked = (s_hub_last_us > 0) && ((now_us - s_hub_last_us) < HUB_TIMEOUT_US);
            ESP_LOGI(TAG, "node%u hub=%s wifi=%lu ble=%lu sweeps=%lu tx=%lu drops=%lu heap=%luB",
                     (unsigned)WN_NODE_ID,
                     linked ? "LOCKED" : "search",
                     (unsigned long)s_wifi_aps,
                     (unsigned long)s_ble_devs,
                     (unsigned long)s_sweeps,
                     (unsigned long)s_tx_pkts,
                     (unsigned long)s_drops,
                     (unsigned long)esp_get_free_heap_size());
        }
    }
}
