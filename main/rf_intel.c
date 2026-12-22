#include "rf_intel.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board_config.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "oui.h"
#include "sdcard.h"

static const char *TAG = "rf_intel";

#define HASH_SLOTS   16384
#define HASH_EMPTY   0xFFFFU
#define SSID_SEC_MAX 256

typedef struct {
    char ssid[WARDRIVE_NAME_LEN];
    bool seen_open;
    bool seen_enc;
} ssid_sec_t;

static SemaphoreHandle_t s_lock;
static rf_node_t        *s_nodes;
static uint16_t         *s_hash;
static ssid_sec_t       *s_ssid_sec;
static size_t            s_node_count;
static size_t            s_ssid_sec_count;
static rf_bands_t        s_bands;
static uint32_t          s_pkt_accum;
static uint32_t          s_pps;
static uint32_t          s_surv_alert_seq;
static uint32_t          s_last_axon_seen_s;
static uint32_t          s_last_fleet_seen_s;
static int               s_latest_surv_idx = -1;
static bool              s_inited;

static uint32_t now_s(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000000ULL);
}

static bool take_lock(void)
{
    return s_lock && xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE;
}

static void give_lock(void)
{
    if (s_lock) xSemaphoreGive(s_lock);
}

static uint32_t hash_key(const uint8_t addr[6], uint8_t kind)
{
    uint32_t h = 2166136261U ^ kind;
    for (int i = 0; i < 6; i++) {
        h ^= addr[i];
        h *= 16777619U;
    }
    return h & (HASH_SLOTS - 1U);
}

static int wifi5_bin(uint8_t ch)
{
    if (ch <= 36) return 0;
    if (ch >= 165) return 15;
    int b = (int)(ch - 36) * 15 / (165 - 36);
    if (b < 0) b = 0;
    if (b > 15) b = 15;
    return b;
}

static void bands_reset_locked(void)
{
    memset(&s_bands, 0, sizeof(s_bands));
    for (int i = 0; i < 14; i++) {
        s_bands.live_w24[i] = -100;
        s_bands.peak_w24[i] = -100;
    }
    for (int i = 0; i < 16; i++) {
        s_bands.live_w5[i]  = -100;
        s_bands.peak_w5[i]  = -100;
        s_bands.live_zig[i] = -100;
        s_bands.peak_zig[i] = -100;
    }
    s_bands.best_ch_24  = 1;
    s_bands.best_ch_5g  = 36;
    s_bands.best_ch_zig = 11;
}

static void update_ssid_security_locked(const char *ssid, uint8_t authmode)
{
    if (!ssid || !ssid[0] || !s_ssid_sec) return;
    bool is_open = (authmode == 0);
    ssid_sec_t *entry = NULL;

    for (size_t i = 0; i < s_ssid_sec_count; i++) {
        if (strcmp(s_ssid_sec[i].ssid, ssid) == 0) {
            entry = &s_ssid_sec[i];
            break;
        }
    }
    if (!entry && s_ssid_sec_count < SSID_SEC_MAX) {
        entry = &s_ssid_sec[s_ssid_sec_count++];
        memset(entry, 0, sizeof(*entry));
        snprintf(entry->ssid, sizeof(entry->ssid), "%s", ssid);
    }
    if (!entry) return;

    if (is_open) entry->seen_open = true;
    else         entry->seen_enc  = true;

    if (entry->seen_open && entry->seen_enc) {
        for (size_t i = 0; i < s_node_count; i++) {
            if (s_nodes[i].kind == RF_KIND_WIFI &&
                strcmp(s_nodes[i].name, ssid) == 0) {
                s_nodes[i].flags |= RF_FLAG_EVIL_TWIN;
            }
        }
    }
}

static bool ssid_is_evil_twin_locked(const char *ssid)
{
    if (!ssid || !ssid[0] || !s_ssid_sec) return false;
    for (size_t i = 0; i < s_ssid_sec_count; i++) {
        if (strcmp(s_ssid_sec[i].ssid, ssid) == 0) {
            return s_ssid_sec[i].seen_open && s_ssid_sec[i].seen_enc;
        }
    }
    return false;
}

static void refresh_node_flags_locked(rf_node_t *n)
{
    uint8_t flags = (uint8_t)(n->flags & RF_FLAG_EVIL_TWIN);
    if (n->kind == RF_KIND_WIFI) {
        if (n->auth == 0)                       flags |= RF_FLAG_OPEN_WIFI;
        else if (n->auth == 1 || n->auth == 2)  flags |= RF_FLAG_WEAK_CRYPTO;
        if (!n->name[0] && n->max_rssi >= -58)  flags |= RF_FLAG_HIDDEN_STRONG;
        if (ssid_is_evil_twin_locked(n->name))  flags |= RF_FLAG_EVIL_TWIN;
    }
    if (n->is_matter)                           flags |= RF_FLAG_MATTER;
    if (oui_is_watchlist(n->addr, n->name))     flags |= RF_FLAG_WATCHLIST;
    n->flags = flags;
}

esp_err_t rf_intel_init(void)
{
    if (s_inited) return ESP_OK;

    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) return ESP_ERR_NO_MEM;
    }

    if (!s_nodes) {
        s_nodes = heap_caps_malloc(sizeof(rf_node_t) * RF_INTEL_MAX_NODES,
                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_nodes) s_nodes = calloc(RF_INTEL_MAX_NODES, sizeof(rf_node_t));
    }
    if (!s_hash) {
        s_hash = heap_caps_malloc(sizeof(uint16_t) * HASH_SLOTS,
                                  MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_hash) s_hash = malloc(sizeof(uint16_t) * HASH_SLOTS);
    }
    if (!s_ssid_sec) {
        s_ssid_sec = heap_caps_malloc(sizeof(ssid_sec_t) * SSID_SEC_MAX,
                                      MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_ssid_sec) s_ssid_sec = calloc(SSID_SEC_MAX, sizeof(ssid_sec_t));
    }
    if (!s_nodes || !s_hash || !s_ssid_sec) {
        ESP_LOGE(TAG, "failed to allocate PSRAM tables");
        return ESP_ERR_NO_MEM;
    }

    s_inited = true;
    rf_intel_reset();
    ESP_LOGI(TAG, "RF intel engine ready (%d nodes, %lu KB PSRAM)",
             RF_INTEL_MAX_NODES,
             (unsigned long)((sizeof(rf_node_t) * RF_INTEL_MAX_NODES +
                              sizeof(uint16_t) * HASH_SLOTS +
                              sizeof(ssid_sec_t) * SSID_SEC_MAX) / 1024));
    return ESP_OK;
}

void rf_intel_reset(void)
{
    if (!s_inited || !take_lock()) return;
    s_node_count = 0;
    s_ssid_sec_count = 0;
    s_pkt_accum = 0;
    s_pps = 0;
    s_surv_alert_seq = 0;
    s_latest_surv_idx = -1;
    memset(s_nodes, 0, sizeof(rf_node_t) * RF_INTEL_MAX_NODES);
    for (size_t i = 0; i < HASH_SLOTS; i++) s_hash[i] = HASH_EMPTY;
    memset(s_ssid_sec, 0, sizeof(ssid_sec_t) * SSID_SEC_MAX);
    bands_reset_locked();
    give_lock();
}

static void rebuild_hash_locked(void)
{
    for (size_t i = 0; i < HASH_SLOTS; i++) s_hash[i] = HASH_EMPTY;
    for (size_t i = 0; i < s_node_count; i++) {
        uint32_t slot = hash_key(s_nodes[i].addr, s_nodes[i].kind);
        for (uint32_t probe = 0; probe < HASH_SLOTS; probe++) {
            uint32_t idx = (slot + probe) & (HASH_SLOTS - 1U);
            if (s_hash[idx] == HASH_EMPTY) {
                s_hash[idx] = (uint16_t)i;
                break;
            }
        }
    }
}

static size_t compact_evict_locked(uint32_t cutoff, size_t max_drop)
{
    size_t evicted = 0;
    int new_latest_surv = -1;
    size_t dst = 0;
    for (size_t src = 0; src < s_node_count; src++) {
        bool drop = (evicted < max_drop &&
                     s_nodes[src].surv_kind == SURV_NONE &&
                     s_nodes[src].last_s <= cutoff);
        if (drop) {
            evicted++;
            continue;
        }
        if ((int)src == s_latest_surv_idx) new_latest_surv = (int)dst;
        if (dst != src) s_nodes[dst] = s_nodes[src];
        dst++;
    }
    s_node_count = dst;
    s_latest_surv_idx = new_latest_surv;
    return evicted;
}

static void evict_stale_locked(uint32_t ts)
{
    uint32_t cutoff = (ts > RF_LIVE_WINDOW_S) ? (ts - RF_LIVE_WINDOW_S) : 0;
    size_t evicted = compact_evict_locked(cutoff, 1024);

    if (evicted < 256) {
        uint32_t min_s = UINT32_MAX, max_s = 0;
        size_t non_surv = 0;
        for (size_t i = 0; i < s_node_count; i++) {
            if (s_nodes[i].surv_kind != SURV_NONE) continue;
            non_surv++;
            if (s_nodes[i].last_s < min_s) min_s = s_nodes[i].last_s;
            if (s_nodes[i].last_s > max_s) max_s = s_nodes[i].last_s;
        }
        if (non_surv > 0) {
            size_t target = (non_surv < 512) ? non_surv : 512;
            uint32_t lo = min_s, hi = max_s;
            while (lo < hi) {
                uint32_t mid = lo + (hi - lo) / 2U;
                size_t cnt = 0;
                for (size_t i = 0; i < s_node_count; i++) {
                    if (s_nodes[i].surv_kind == SURV_NONE && s_nodes[i].last_s <= mid) cnt++;
                }
                if (cnt < target) lo = mid + 1U;
                else              hi = mid;
            }
            evicted += compact_evict_locked(lo, target);
        }
    }

    if (evicted > 0) {
        rebuild_hash_locked();
        ESP_LOGI(TAG, "evicted %u stale nodes (now %u)",
                 (unsigned)evicted, (unsigned)s_node_count);
    }
}

static int find_or_insert_locked(const uint8_t addr[6], uint8_t kind, uint32_t ts, bool *is_new)
{
    for (int attempt = 0; attempt < 2; attempt++) {
        uint32_t slot = hash_key(addr, kind);
        for (uint32_t probe = 0; probe < HASH_SLOTS; probe++) {
            uint32_t idx = (slot + probe) & (HASH_SLOTS - 1U);
            uint16_t ni = s_hash[idx];
            if (ni == HASH_EMPTY) {
                if (s_node_count >= RF_INTEL_MAX_NODES) {
                    if (attempt == 0) {
                        evict_stale_locked(ts);
                        break; /* retry hash probe after compaction */
                    }
                    return -1;
                }
                int new_idx = (int)s_node_count++;
                s_hash[idx] = (uint16_t)new_idx;
                *is_new = true;
                return new_idx;
            }
            if (s_nodes[ni].kind == kind && memcmp(s_nodes[ni].addr, addr, 6) == 0) {
                *is_new = false;
                return (int)ni;
            }
        }
    }
    return -1;
}

void rf_intel_ingest(uint8_t raw_kind, const uint8_t addr[6], const char *name,
                     uint8_t authmode, uint8_t channel, int8_t rssi,
                     bool is_matter)
{
    rf_intel_ingest_src(0, raw_kind, addr, name, authmode, channel, rssi, is_matter);
}

void rf_intel_ingest_src(uint8_t source_id, uint8_t raw_kind, const uint8_t addr[6],
                         const char *name, uint8_t authmode, uint8_t channel,
                         int8_t rssi, bool is_matter)
{
    if (!s_inited || !addr || !take_lock()) return;

    uint8_t src_bit = (uint8_t)(1U << (source_id < 8U ? source_id : 7U));
    s_pkt_accum++;
    uint32_t ts = now_s();

    bool        emit_alert = false;
    const char *alert_badge = NULL;
    char        alert_detail[WARDRIVE_NAME_LEN];
    int         alert_rssi = rssi;
    alert_detail[0] = '\0';

    bool is_new = false;
    int ni = find_or_insert_locked(addr, raw_kind, ts, &is_new);
    if (ni >= 0) {
        rf_node_t *n = &s_nodes[ni];
        uint32_t prev_last_s = n->last_s;
        if (is_new) {
            memset(n, 0, sizeof(*n));
            memcpy(n->addr, addr, 6);
            n->kind = raw_kind;
            n->auth = authmode;
            n->channel = channel;
            n->source_mask = src_bit;
            n->last_node_id = source_id;
            n->is_matter = (raw_kind == RF_KIND_BLE && is_matter);
            n->cur_rssi = rssi;
            n->prev_rssi = rssi;
            n->min_rssi = rssi;
            n->max_rssi = rssi;
            n->rssi_hist[0] = rssi;
            n->hist_count = 1;
            n->seen_count = 1;
            n->first_s = ts;
            n->last_s = ts;
            if (name && name[0]) snprintf(n->name, sizeof(n->name), "%s", name);
            n->vendor = oui_lookup(addr, n->name);
        } else {
            n->prev_rssi = n->cur_rssi;
            n->cur_rssi = rssi;
            n->source_mask |= src_bit;
            n->last_node_id = source_id;
            if (rssi < n->min_rssi) n->min_rssi = rssi;
            if (rssi > n->max_rssi) n->max_rssi = rssi;
            if (channel != 0) n->channel = channel;
            if (raw_kind == RF_KIND_WIFI) n->auth = authmode;
            if (raw_kind == RF_KIND_BLE && is_matter) n->is_matter = true;
            if (name && name[0] && (!n->name[0] || raw_kind == RF_KIND_BLE)) {
                snprintf(n->name, sizeof(n->name), "%s", name);
                n->vendor = oui_lookup(addr, n->name);
            }
            if (n->hist_count < RF_HIST_LEN) {
                n->rssi_hist[n->hist_count++] = rssi;
            } else {
                memmove(&n->rssi_hist[0], &n->rssi_hist[1], RF_HIST_LEN - 1);
                n->rssi_hist[RF_HIST_LEN - 1] = rssi;
            }
            n->seen_count++;
            n->last_s = ts;
        }

        if (raw_kind == RF_KIND_WIFI && name && name[0]) {
            update_ssid_security_locked(name, authmode);
        }
        refresh_node_flags_locked(n);
        n->surv_kind = (uint8_t)oui_classify_surveillance(n->addr, n->name, raw_kind == RF_KIND_BLE);
        bool axon_recent  = (s_last_axon_seen_s > 0 && ts >= s_last_axon_seen_s && (ts - s_last_axon_seen_s) <= 15U);
        if (n->surv_kind == SURV_NONE && raw_kind == RF_KIND_WIFI &&
            axon_recent && oui_is_commercial_router(n->addr, n->name)) {
            n->surv_kind = SURV_FLEET;
        }
        if (n->surv_kind == SURV_AXON) {
            s_last_axon_seen_s = ts;
            axon_recent = true;
        } else if (n->surv_kind == SURV_FLEET) {
            s_last_fleet_seen_s = ts;
        }
        bool fleet_recent = (s_last_fleet_seen_s > 0 && ts >= s_last_fleet_seen_s && (ts - s_last_fleet_seen_s) <= 15U);
        if (n->surv_kind != SURV_NONE) {
            s_latest_surv_idx = ni;
            if (is_new || (ts >= prev_last_s && (ts - prev_last_s) >= 25U)) {
                s_surv_alert_seq++;
                emit_alert = true;
                if ((n->surv_kind == SURV_AXON || n->surv_kind == SURV_FLEET) &&
                    axon_recent && fleet_recent) {
                    alert_badge = "PATROL";
                } else {
                    alert_badge = oui_surv_badge((surv_kind_t)n->surv_kind);
                }
                alert_rssi = (int)n->cur_rssi;
                if (n->name[0]) {
                    snprintf(alert_detail, sizeof(alert_detail), "%s", n->name);
                } else {
                    snprintf(alert_detail, sizeof(alert_detail),
                             "%02X:%02X:%02X:%02X:%02X:%02X",
                             n->addr[0], n->addr[1], n->addr[2],
                             n->addr[3], n->addr[4], n->addr[5]);
                }
            }
        }
    }

    if (raw_kind == RF_KIND_WIFI) {
        if (channel >= 1 && channel <= 14) {
            int idx = channel - 1;
            if (rssi > s_bands.live_w24[idx]) s_bands.live_w24[idx] = rssi;
            if (rssi > s_bands.peak_w24[idx]) s_bands.peak_w24[idx] = rssi;
            if (is_new && s_bands.cnt_w24[idx] < 255) s_bands.cnt_w24[idx]++;
        } else if (channel > 14) {
            int idx = wifi5_bin(channel);
            if (rssi > s_bands.live_w5[idx]) s_bands.live_w5[idx] = rssi;
            if (rssi > s_bands.peak_w5[idx]) s_bands.peak_w5[idx] = rssi;
            if (is_new && s_bands.cnt_w5[idx] < 255) s_bands.cnt_w5[idx]++;
        }
    } else if (raw_kind == RF_KIND_ZIGBEE) {
        if (channel >= 11 && channel <= 26) {
            int idx = channel - 11;
            if (rssi > s_bands.live_zig[idx]) s_bands.live_zig[idx] = rssi;
            if (rssi > s_bands.peak_zig[idx]) s_bands.peak_zig[idx] = rssi;
            if (is_new && s_bands.cnt_zig[idx] < 255) s_bands.cnt_zig[idx]++;
        }
    }

    give_lock();

    /* Log surveillance alerts outside rf_intel lock to avoid lock inversion / SD blocking. */
    if (emit_alert) {
        wardrive_log_alert(alert_badge, alert_detail, alert_rssi);
    }
}

static int score_band_bin(int8_t live, uint8_t cnt)
{
    int e = (live > -100) ? (live + 100) : 0;
    return e + (int)cnt * 12;
}

void rf_intel_tick_1hz(void)
{
    if (!s_inited || !take_lock()) return;

    s_pps = s_pkt_accum;
    s_pkt_accum = 0;

    for (int i = 0; i < 14; i++) {
        if (s_bands.live_w24[i] > -100) {
            int v = (int)s_bands.live_w24[i] - 3;
            s_bands.live_w24[i] = (int8_t)(v < -100 ? -100 : v);
        }
    }
    for (int i = 0; i < 16; i++) {
        if (s_bands.live_w5[i] > -100) {
            int v = (int)s_bands.live_w5[i] - 3;
            s_bands.live_w5[i] = (int8_t)(v < -100 ? -100 : v);
        }
        if (s_bands.live_zig[i] > -100) {
            int v = (int)s_bands.live_zig[i] - 3;
            s_bands.live_zig[i] = (int8_t)(v < -100 ? -100 : v);
        }
    }

    /* Cleanest non-overlapping 2.4 GHz Wi-Fi channel among 1, 6, 11 */
    static const uint8_t cand24[3] = { 1, 6, 11 };
    int best24_score = 1 << 20;
    for (int k = 0; k < 3; k++) {
        int idx = cand24[k] - 1;
        int sc = score_band_bin(s_bands.peak_w24[idx], s_bands.cnt_w24[idx]);
        if (sc < best24_score) {
            best24_score = sc;
            s_bands.best_ch_24 = cand24[k];
        }
    }

    /* Cleanest 5 GHz UNII channel among 36, 48, 149, 161 */
    static const uint8_t cand5[4] = { 36, 48, 149, 161 };
    int best5_score = 1 << 20;
    for (int k = 0; k < 4; k++) {
        int idx = wifi5_bin(cand5[k]);
        int sc = score_band_bin(s_bands.peak_w5[idx], s_bands.cnt_w5[idx]);
        if (sc < best5_score) {
            best5_score = sc;
            s_bands.best_ch_5g = cand5[k];
        }
    }

    /* Cleanest 802.15.4 channel (minimizes overlap with 2.4G Wi-Fi) among 11, 15, 20, 25 */
    static const uint8_t candz[4] = { 11, 15, 20, 25 };
    int bestz_score = 1 << 20;
    for (int k = 0; k < 4; k++) {
        int idx = candz[k] - 11;
        int sc = score_band_bin(s_bands.peak_zig[idx], s_bands.cnt_zig[idx]);
        if (sc < bestz_score) {
            bestz_score = sc;
            s_bands.best_ch_zig = candz[k];
        }
    }

    give_lock();
}

static bool matches_filter(const rf_node_t *n, int filter_mode)
{
    switch (filter_mode) {
    case RF_FILTER_WIFI:   return n->kind == RF_KIND_WIFI;
    case RF_FILTER_BLE:    return n->kind == RF_KIND_BLE;
    case RF_FILTER_MATTER: return n->kind == RF_KIND_BLE && n->is_matter;
    case RF_FILTER_ZIGBEE: return n->kind == RF_KIND_ZIGBEE;
    case RF_FILTER_NOTABLE:
        return (n->flags & (RF_FLAG_EVIL_TWIN | RF_FLAG_OPEN_WIFI | RF_FLAG_WEAK_CRYPTO |
                            RF_FLAG_HIDDEN_STRONG | RF_FLAG_WATCHLIST | RF_FLAG_MATTER)) != 0;
    case RF_FILTER_NODE1:  return (n->source_mask & 0xFEU) != 0; /* any external node 1..7 */
    case RF_FILTER_ALL:
    default:
        return true;
    }
}

static int node_score(const rf_node_t *n, int filter_mode, bool sort_rssi, uint32_t ts)
{
    if (filter_mode == RF_FILTER_NOTABLE) {
        int s = 0;
        if (n->flags & RF_FLAG_EVIL_TWIN)     s += 10000;
        if (n->flags & RF_FLAG_WATCHLIST)     s += 6000;
        if (n->flags & RF_FLAG_OPEN_WIFI)     s += 4000;
        if (n->flags & RF_FLAG_WEAK_CRYPTO)   s += 3000;
        if (n->flags & RF_FLAG_MATTER)        s += 2500;
        if (n->flags & RF_FLAG_HIDDEN_STRONG) s += 2000;
        return s + (int)n->cur_rssi + 120;
    }
    if (sort_rssi) {
        int fresh = (ts >= n->last_s && (ts - n->last_s) <= RF_LIVE_WINDOW_S) ? 200 : 0;
        return fresh + ((int)n->cur_rssi + 128);
    }
    return (int)n->last_s;
}

size_t rf_intel_query(int filter_mode, bool sort_rssi, rf_node_t *out, size_t max)
{
    if (!s_inited || !out || max == 0 || !take_lock()) return 0;

    uint32_t ts = now_s();
    size_t out_n = 0;
    int    out_scores[64];
    size_t cap = max < 64 ? max : 64;

    for (size_t i = 0; i < s_node_count; i++) {
        const rf_node_t *n = &s_nodes[i];
        if (!matches_filter(n, filter_mode)) continue;

        int sc = node_score(n, filter_mode, sort_rssi, ts);

        if (out_n < cap) {
            size_t pos = out_n;
            while (pos > 0 && sc > out_scores[pos - 1]) {
                out[pos] = out[pos - 1];
                out_scores[pos] = out_scores[pos - 1];
                pos--;
            }
            out[pos] = *n;
            out_scores[pos] = sc;
            out_n++;
        } else if (sc > out_scores[cap - 1]) {
            size_t pos = cap - 1;
            while (pos > 0 && sc > out_scores[pos - 1]) {
                out[pos] = out[pos - 1];
                out_scores[pos] = out_scores[pos - 1];
                pos--;
            }
            out[pos] = *n;
            out_scores[pos] = sc;
        }
    }

    /* If SEC alerts filter had nothing yet, fall back to top strongest nodes overall. */
    if (filter_mode == RF_FILTER_NOTABLE && out_n == 0) {
        give_lock();
        return rf_intel_query(RF_FILTER_ALL, true, out, cap);
    }

    give_lock();
    return out_n;
}

bool rf_intel_find(const uint8_t addr[6], uint8_t kind, rf_node_t *out)
{
    if (!s_inited || !addr || !out || !take_lock()) return false;

    uint32_t slot = hash_key(addr, kind);
    bool found = false;
    for (uint32_t probe = 0; probe < HASH_SLOTS; probe++) {
        uint32_t idx = (slot + probe) & (HASH_SLOTS - 1U);
        uint16_t ni = s_hash[idx];
        if (ni == HASH_EMPTY) break;
        if (s_nodes[ni].kind == kind && memcmp(s_nodes[ni].addr, addr, 6) == 0) {
            *out = s_nodes[ni];
            found = true;
            break;
        }
    }

    give_lock();
    return found;
}

void rf_intel_get_bands(rf_bands_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!s_inited || !take_lock()) return;
    *out = s_bands;
    give_lock();
}

void rf_intel_get_summary(rf_summary_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!s_inited || !take_lock()) return;

    out->total_nodes = (uint32_t)s_node_count;
    out->pps = s_pps;

    typedef struct { const char *v; uint16_t c; } v_acc_t;
    v_acc_t vacc[48] = {0};
    size_t v_n = 0;

    uint32_t ts = now_s();
    for (size_t i = 0; i < s_node_count; i++) {
        const rf_node_t *n = &s_nodes[i];
        if (ts >= n->last_s && (ts - n->last_s) <= RF_LIVE_WINDOW_S) {
            out->live_nodes++;
            if (n->kind == RF_KIND_WIFI) {
                out->live_wifi++;
                if (n->channel > 14) out->live_wifi_5g++;
            } else if (n->kind == RF_KIND_BLE) {
                out->live_ble++;
                if (n->is_matter) out->live_matter++;
            } else if (n->kind == RF_KIND_ZIGBEE) {
                out->live_zigbee++;
            }
        }
        if (n->kind == RF_KIND_WIFI) {
            switch (n->auth) {
            case 0:  out->open_cnt++; break;
            case 1:  out->wep_cnt++;  break;
            case 2:  out->wpa_cnt++;  break;
            case 6:
            case 7:
            case 9:  out->wpa3_cnt++; break;
            default: out->wpa2_cnt++; break;
            }
        }
        if (n->flags & RF_FLAG_EVIL_TWIN)     out->evil_twin_cnt++;
        if (n->flags & RF_FLAG_WATCHLIST)     out->watchlist_cnt++;
        if (n->flags & RF_FLAG_HIDDEN_STRONG) out->hidden_strong_cnt++;
        if (n->flags & RF_FLAG_MATTER)        out->matter_cnt++;
        switch (n->surv_kind) {
        case SURV_FLOCK: out->flock_cnt++; break;
        case SURV_RAVEN: out->raven_cnt++; break;
        case SURV_AXON:  out->axon_cnt++;  break;
        case SURV_FLEET: out->fleet_cnt++; break;
        default: break;
        }

        const char *ven = n->vendor;
        if (ven && strcmp(ven, "Unknown OUI") != 0 && strcmp(ven, "Private MAC") != 0) {
            bool hit = false;
            for (size_t k = 0; k < v_n; k++) {
                if (strcmp(vacc[k].v, ven) == 0) {
                    vacc[k].c++;
                    hit = true;
                    break;
                }
            }
            if (!hit && v_n < 48) {
                vacc[v_n].v = ven;
                vacc[v_n].c = 1;
                v_n++;
            }
        }
    }

    for (size_t a = 0; a < v_n; a++) {
        for (size_t b = a + 1; b < v_n; b++) {
            if (vacc[b].c > vacc[a].c) {
                v_acc_t tmp = vacc[a];
                vacc[a] = vacc[b];
                vacc[b] = tmp;
            }
        }
    }
    for (size_t k = 0; k < 5 && k < v_n; k++) {
        out->top_vendors[k].vendor = vacc[k].v;
        out->top_vendors[k].count  = vacc[k].c;
    }

    out->surv_alert_seq = s_surv_alert_seq;
    if (s_latest_surv_idx >= 0 && (size_t)s_latest_surv_idx < s_node_count) {
        const rf_node_t *ln = &s_nodes[s_latest_surv_idx];
        uint32_t ts = now_s();
        out->latest_surv.valid     = true;
        out->latest_surv.surv_kind = ln->surv_kind;
        out->latest_surv.rf_kind   = ln->kind;
        memcpy(out->latest_surv.addr, ln->addr, 6);
        out->latest_surv.channel   = ln->channel;
        out->latest_surv.rssi      = ln->cur_rssi;
        out->latest_surv.age_s     = (ts >= ln->last_s) ? (ts - ln->last_s) : 0;
        snprintf(out->latest_surv.name, sizeof(out->latest_surv.name), "%s", ln->name);
    }

    give_lock();
}

static void json_esc(const char *in, char *out, size_t sz)
{
    size_t o = 0;
    for (const char *p = in; p && *p && o + 2 < sz; p++) {
        if (*p == '"' || *p == '\\') {
            if (o + 3 >= sz) break;
            out[o++] = '\\';
            out[o++] = *p;
        } else if ((unsigned char)*p >= 0x20) {
            out[o++] = *p;
        }
    }
    out[o] = '\0';
}

esp_err_t rf_intel_export_json(char *saved_name, size_t sz)
{
    if (!sdcard_mounted()) return ESP_ERR_INVALID_STATE;

    rf_summary_t sum;
    rf_bands_t   bands;
    rf_node_t   *top = malloc(sizeof(rf_node_t) * 40);
    if (!top) return ESP_ERR_NO_MEM;

    rf_intel_get_summary(&sum);
    rf_intel_get_bands(&bands);
    size_t tn = rf_intel_query(RF_FILTER_ALL, true, top, 40);

    char fname[36];
    snprintf(fname, sizeof(fname), "intel-%06lu.json", (unsigned long)now_s());
    char path[64];
    snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, fname);

    FILE *f = fopen(path, "w");
    if (!f) {
        free(top);
        return ESP_FAIL;
    }

    fprintf(f, "{\n  \"uptime_s\": %lu,\n  \"total_nodes\": %lu,\n  \"pps\": %lu,\n",
            (unsigned long)now_s(), (unsigned long)sum.total_nodes, (unsigned long)sum.pps);
    fprintf(f, "  \"security\": {\"open\": %lu, \"wep\": %lu, \"wpa\": %lu, \"wpa2\": %lu, "
               "\"wpa3\": %lu, \"evil_twins\": %lu, \"watchlist\": %lu, \"matter\": %lu},\n",
            (unsigned long)sum.open_cnt, (unsigned long)sum.wep_cnt, (unsigned long)sum.wpa_cnt,
            (unsigned long)sum.wpa2_cnt, (unsigned long)sum.wpa3_cnt,
            (unsigned long)sum.evil_twin_cnt, (unsigned long)sum.watchlist_cnt,
            (unsigned long)sum.matter_cnt);
    fprintf(f, "  \"best_channels\": {\"wifi_24\": %u, \"wifi_5g\": %u, \"zigbee_154\": %u},\n",
            (unsigned)bands.best_ch_24, (unsigned)bands.best_ch_5g, (unsigned)bands.best_ch_zig);

    fprintf(f, "  \"top_vendors\": [");
    for (int i = 0; i < 5 && sum.top_vendors[i].vendor; i++) {
        fprintf(f, "%s{\"vendor\":\"%s\",\"count\":%u}", i ? "," : "",
                sum.top_vendors[i].vendor, (unsigned)sum.top_vendors[i].count);
    }
    fprintf(f, "],\n  \"top_nodes\": [\n");

    char esc[72];
    for (size_t i = 0; i < tn; i++) {
        const rf_node_t *n = &top[i];
        json_esc(n->name, esc, sizeof(esc));
        const char *kstr = (n->kind == RF_KIND_WIFI) ? "WIFI" :
                           (n->is_matter ? "MATTER" : (n->kind == RF_KIND_BLE ? "BLE" : "ZIGBEE"));
        const char *src_s = "P4";
        uint8_t m = n->source_mask & 0x0FU;
        switch (m) {
        case 0x01U: src_s = "P4";    break;
        case 0x02U: src_s = "N1";    break;
        case 0x04U: src_s = "N2";    break;
        case 0x08U: src_s = "N3";    break;
        case 0x03U: src_s = "P4+N1"; break;
        case 0x05U: src_s = "P4+N2"; break;
        case 0x09U: src_s = "P4+N3"; break;
        case 0x06U: src_s = "N1+N2"; break;
        case 0x0AU: src_s = "N1+N3"; break;
        case 0x0CU: src_s = "N2+N3"; break;
        default:    src_s = (m & 0xFEU) ? "MULTI" : "P4"; break;
        }
        fprintf(f, "    {\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\",\"type\":\"%s\",\"src\":\"%s\","
                   "\"ch\":%u,\"rssi\":%d,\"min\":%d,\"max\":%d,\"seen\":%lu,"
                   "\"flags\":%u,\"vendor\":\"%s\",\"name\":\"%s\"}%s\n",
                n->addr[0], n->addr[1], n->addr[2], n->addr[3], n->addr[4], n->addr[5],
                kstr, src_s, (unsigned)n->channel, (int)n->cur_rssi, (int)n->min_rssi, (int)n->max_rssi,
                (unsigned long)n->seen_count, (unsigned)n->flags,
                n->vendor ? n->vendor : "Unknown", esc, (i + 1 < tn) ? "," : "");
    }
    fprintf(f, "  ]\n}\n");
    fclose(f);
    free(top);

    if (saved_name && sz > 0) snprintf(saved_name, sz, "%s", fname);
    ESP_LOGI(TAG, "exported %s (%u nodes)", path, (unsigned)tn);
    return ESP_OK;
}
