/*
 * node3_main.c — External Node 3 firmware for Waveshare ESP32-C5-Zero
 * + HiLetgo 1.5" 128x128 SH1107 I2C OLED (SDA=GPIO4, SCL=GPIO5).
 *
 * Scans dual-band 2.4 GHz (ch 1..13) + 5 GHz (UNII-1/2/3) Wi-Fi 6 and passive
 * BLE 5, updates a live SH1107 OLED HUD (~4-5 Hz), and reports packed ESP-NOW
 * batches + heartbeats to the P4's wired XIAO ESP32-C5 hub on
 * WN_ESPNOW_CHANNEL_5G (5 GHz Channel 149).
 *
 * Hardware notes (from esp32c5-waveshare-zero/esp32c5_eyes/board_config.h):
 *   - Flash size: 4 MB
 *   - OLED I2C: SDA=GPIO4, SCL=GPIO5 (default rot=2, 180 deg)
 *   - WS2812 RGB LED: GPIO27 (R/G channels swapped in Waveshare C5 hardware!)
 *   - BOOT button: GPIO28 (active-low with internal pull-up; press to rotate OLED)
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
#include "nvs.h"
#include "nvs_flash.h"

#include "node_proto.h"
#include "sh1107_hud.h"

#ifndef WN_NODE_ID
#define WN_NODE_ID 3U
#endif

#define HUB_ESPNOW_CH      WN_ESPNOW_CHANNEL_5G /* 5 GHz Channel 149 */

static const char *TAG = "node3";

#define OLED_SDA_PIN       4U
#define OLED_SCL_PIN       5U
#define WS2812_GPIO        GPIO_NUM_27
#define BOOT_BTN_GPIO      GPIO_NUM_28
#define RMT_RES_HZ         10000000U /* 10 MHz -> 100 ns/tick */

#define OBS_CACHE_SIZE     384U
#define OBS_Q_LEN          96U
#define SCAN_REC_MAX       32U
#define REFRESH_MS         5000U
#define BLE_WINDOW_MS      550U
#define BLE_EVERY_CH       14U
#define HUB_TIMEOUT_US     6000000LL
#define MAX_UNICAST_FAILS  12U

#define NVS_NS             "n3hud"

/* Interleaved dual-band scan list (US 2.4 GHz ch 1..11 + 5 GHz non-DFS + DFS). */
static const uint8_t CHANNELS_ALL[] = {
    1, 36, 6, 40, 11, 44, 2, 48, 7, 149, 153, 3, 157, 8, 161, 165,
    4, 52, 9, 56, 5, 60, 10, 64,
    100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140, 144
};
#define NUM_CH_ALL (sizeof(CHANNELS_ALL) / sizeof(CHANNELS_ALL[0]))

static const uint8_t BROADCAST_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

static bool is_dfs_5g(uint8_t ch)
{
    return (ch >= 52U && ch <= 144U);
}

/* ---- Waveshare C5-Zero WS2812 (R/G swapped!) ---------------------------- */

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

/* Waveshare ESP32-C5 swaps Red and Green on the WS2812: send (r, g, b) raw. */
static void ws2812_set(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_led_chan || !s_led_enc) return;
    uint8_t raw[3] = { r, g, b };
    rmt_transmit_config_t tcfg = { .loop_count = 0 };
    (void)rmt_transmit(s_led_chan, s_led_enc, raw, sizeof(raw), &tcfg);
}

/* ---- NVS rotation persistence ------------------------------------------- */

static uint8_t load_rotation(void)
{
    nvs_handle_t h;
    uint8_t rot = 2U; /* default 180 deg */
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        (void)nvs_get_u8(h, "rot", &rot);
        nvs_close(h);
    }
    return rot & 3U;
}

static void save_rotation(uint8_t rot)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        (void)nvs_set_u8(h, "rot", rot & 3U);
        (void)nvs_commit(h);
        nvs_close(h);
    }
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
static volatile int8_t  s_hub_rssi = -100;
static volatile int64_t s_hub_last_us;
static volatile uint8_t s_unicast_fails;
static volatile uint8_t s_last_tx_ok;
static volatile uint8_t s_cur_ch = HUB_ESPNOW_CH;

static uint16_t s_seq;
static uint32_t s_wifi_2g_aps;
static uint32_t s_wifi_5g_aps;
static uint32_t s_ble_devs;
static uint32_t s_sweeps;
static uint32_t s_tx_pkts;
static uint32_t s_drops;

static char     s_last_hdr[24];
static char     s_last_name[24];
static int64_t  s_led_pulse_until_us;
static uint8_t  s_pulse_r, s_pulse_g, s_pulse_b;
static int      s_btn_prev = 1;
static int64_t  s_btn_last_us;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000LL);
}

static void note_last_discovery(const wn_obs_item_t *it)
{
    if (!it) return;
    if (it->kind == WN_OBS_WIFI) {
        snprintf(s_last_hdr, sizeof(s_last_hdr), "%s CH%u %ddB",
                 it->channel > 14U ? "5G" : "2G",
                 (unsigned)it->channel,
                 (int)it->rssi);
    } else {
        snprintf(s_last_hdr, sizeof(s_last_hdr), "BLE5 %ddB", (int)it->rssi);
    }
    if (it->name_len > 0) {
        size_t n = it->name_len < 20 ? it->name_len : 20;
        memcpy(s_last_name, it->name, n);
        s_last_name[n] = '\0';
    } else {
        snprintf(s_last_name, sizeof(s_last_name), "%02X:%02X:%02X:%02X:%02X:%02X",
                 it->addr[0], it->addr[1], it->addr[2],
                 it->addr[3], it->addr[4], it->addr[5]);
    }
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
                if (name_len > 0 && name) {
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

/* ---- ESP-NOW callbacks (5 GHz Ch 149) ----------------------------------- */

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
    s_hub_rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : -100;
    s_unicast_fails = 0;
    if (!s_hub_locked || memcmp(s_hub_mac, info->src_addr, 6) != 0) {
        memcpy(s_hub_mac, info->src_addr, 6);
        if (!esp_now_is_peer_exist(s_hub_mac)) {
            esp_now_peer_info_t peer = { 0 };
            memcpy(peer.peer_addr, s_hub_mac, 6);
            peer.channel = 0; /* follow current tuned channel (149) */
            peer.ifidx   = WIFI_IF_STA;
            peer.encrypt = false;
            (void)esp_now_add_peer(&peer);
        }
        s_hub_locked = true;
        ESP_LOGI(TAG, "Locked to 5G hub %02X:%02X:%02X:%02X:%02X:%02X (ch %u)",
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
            ESP_LOGW(TAG, "Unicast failed %u times — re-discovering 5G hub",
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

static void poll_boot_button(int64_t now_us)
{
    int lvl = gpio_get_level(BOOT_BTN_GPIO);
    if (s_btn_prev == 1 && lvl == 0 && (now_us - s_btn_last_us) >= 250000LL) {
        s_btn_last_us = now_us;
        uint8_t rot = (uint8_t)((sh1107_hud_get_rotation() + 1U) & 3U);
        sh1107_hud_set_rotation(rot);
        save_rotation(rot);
        ESP_LOGI(TAG, "BOOT pressed: OLED rotation -> %u (%u deg)",
                 (unsigned)rot, (unsigned)(rot * 90U));
    }
    s_btn_prev = lvl;
}

static void refresh_oled(int64_t now_us)
{
    bool linked = (s_hub_last_us > 0) && ((now_us - s_hub_last_us) < HUB_TIMEOUT_US);
    sh1107_hud_data_t hud = {
        .node_id    = WN_NODE_ID,
        .hub_ch     = HUB_ESPNOW_CH,
        .hub_locked = linked,
        .hub_rssi   = s_hub_rssi,
        .cur_ch     = s_cur_ch,
        .wifi_2g    = s_wifi_2g_aps,
        .wifi_5g    = s_wifi_5g_aps,
        .ble_devs   = s_ble_devs,
        .sweeps     = s_sweeps,
        .tx_pkts    = s_tx_pkts,
        .drops      = s_drops,
    };
    strlcpy(hud.last_hdr, s_last_hdr, sizeof(hud.last_hdr));
    strlcpy(hud.last_name, s_last_name, sizeof(hud.last_name));
    (void)sh1107_hud_render(&hud);
}

static void flush_obs_on_hub_ch(void)
{
    (void)esp_wifi_set_channel(HUB_ESPNOW_CH, WIFI_SECOND_CHAN_NONE);
    s_cur_ch = HUB_ESPNOW_CH;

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
        .wifi_aps = s_wifi_2g_aps + s_wifi_5g_aps,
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

/* ---- Passive NimBLE 5 observer ------------------------------------------ */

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
        note_last_discovery(&it);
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

/* ---- Main single-task dual-band radio + OLED coordinator ---------------- */

void app_main(void)
{
    ESP_LOGI(TAG, "Node %u (Waveshare ESP32-C5-Zero + SH1107 OLED) starting — 5G ESP-NOW ch=%u",
             (unsigned)WN_NODE_ID, (unsigned)HUB_ESPNOW_CH);

    ws2812_init();
    ws2812_set(24, 12, 0);

    gpio_config_t btn = {
        .pin_bit_mask = 1ULL << BOOT_BTN_GPIO,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&btn);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    uint8_t rot = load_rotation();
    (void)sh1107_hud_init(OLED_SDA_PIN, OLED_SCL_PIN, rot);
    refresh_oled(esp_timer_get_time());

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
    ESP_ERROR_CHECK(esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO));
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(80));
    ESP_ERROR_CHECK(esp_wifi_set_channel(HUB_ESPNOW_CH, WIFI_SECOND_CHAN_NONE));
    ESP_ERROR_CHECK(esp_wifi_get_mac(WIFI_IF_STA, s_node_mac));

    ESP_ERROR_CHECK(esp_now_init());
    ESP_ERROR_CHECK(esp_now_register_send_cb(on_espnow_send));
    ESP_ERROR_CHECK(esp_now_register_recv_cb(on_espnow_recv));

    esp_now_peer_info_t bcast = { 0 };
    memcpy(bcast.peer_addr, BROADCAST_MAC, 6);
    bcast.channel = 0; /* follow current tuned channel (149) */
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

    ESP_LOGI(TAG, "Node %u ready MAC=%02X:%02X:%02X:%02X:%02X:%02X ESP-NOW 5G ch=%u oled=%s heap=%luB",
             (unsigned)WN_NODE_ID,
             s_node_mac[0], s_node_mac[1], s_node_mac[2],
             s_node_mac[3], s_node_mac[4], s_node_mac[5],
             (unsigned)HUB_ESPNOW_CH,
             sh1107_hud_available() ? "OK" : "missing",
             (unsigned long)esp_get_free_heap_size());

    wifi_ap_record_t recs[SCAN_REC_MAX];
    size_t   ch_idx       = 0;
    uint32_t ch_since_ble = 0;
    int64_t  last_hb_us   = 0;
    int64_t  last_log_us  = 0;
    int64_t  last_oled_us = 0;

    for (;;) {
        /* 1. Scan a slice of 2 channels sequentially (2.4G + 5G interleaved). */
        for (int k = 0; k < 2; k++) {
            uint8_t ch = CHANNELS_ALL[ch_idx];
            s_cur_ch = ch;
            wifi_scan_config_t sc = { 0 };
            sc.channel     = ch;
            sc.show_hidden = true;
            if (is_dfs_5g(ch)) {
                sc.scan_type         = WIFI_SCAN_TYPE_PASSIVE;
                sc.scan_time.passive = 75;
            } else {
                sc.scan_type            = WIFI_SCAN_TYPE_ACTIVE;
                sc.scan_time.active.min = 35;
                sc.scan_time.active.max = 65;
            }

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
                            if (is_new) {
                                if (it.channel > 14U) s_wifi_5g_aps++;
                                else                  s_wifi_2g_aps++;
                            }
                            note_last_discovery(&it);
                            enqueue_obs(&it);
                        }
                    }
                }
            }

            ch_idx++;
            ch_since_ble++;
            if (ch_idx >= NUM_CH_ALL) {
                ch_idx = 0;
                s_sweeps++;
            }
            if (ch_since_ble >= BLE_EVERY_CH) {
                ch_since_ble = 0;
                flush_obs_on_hub_ch();
                run_ble_window();
            }
        }

        /* 2. Park back on 5 GHz hub channel 149 and flush queued observations. */
        flush_obs_on_hub_ch();

        /* 3. Periodic 1 Hz heartbeat + 25 ms dwell for instant hub beacon reply. */
        int64_t now_us = esp_timer_get_time();
        if ((now_us - last_hb_us) >= 1000000LL) {
            last_hb_us = now_us;
            send_node_hb();
        }
        vTaskDelay(pdMS_TO_TICKS(25));

        now_us = esp_timer_get_time();
        poll_boot_button(now_us);
        update_status_led(now_us);

        /* 4. Refresh SH1107 OLED HUD (~4-5 Hz). */
        if ((now_us - last_oled_us) >= 220000LL) {
            last_oled_us = now_us;
            refresh_oled(now_us);
        }

        if ((now_us - last_log_us) >= 5000000LL) {
            last_log_us = now_us;
            bool linked = (s_hub_last_us > 0) && ((now_us - s_hub_last_us) < HUB_TIMEOUT_US);
            ESP_LOGI(TAG, "node%u hub=%s(ch%u) 2g=%lu 5g=%lu ble=%lu sweeps=%lu tx=%lu drops=%lu oled=%s heap=%luB",
                     (unsigned)WN_NODE_ID,
                     linked ? "LOCKED" : "search",
                     (unsigned)HUB_ESPNOW_CH,
                     (unsigned long)s_wifi_2g_aps,
                     (unsigned long)s_wifi_5g_aps,
                     (unsigned long)s_ble_devs,
                     (unsigned long)s_sweeps,
                     (unsigned long)s_tx_pkts,
                     (unsigned long)s_drops,
                     sh1107_hud_available() ? "OK" : "no",
                     (unsigned long)esp_get_free_heap_size());
        }
    }
}
