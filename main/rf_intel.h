#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "wardrive.h"

#define RF_INTEL_MAX_NODES 8192
#define RF_LIVE_WINDOW_S   30U   /* node counts as "live" if heard this recently */
#define RF_HIST_LEN        32

#define RF_KIND_WIFI       0
#define RF_KIND_BLE        1
#define RF_KIND_ZIGBEE     2

#define RF_FILTER_WIFI     0
#define RF_FILTER_BLE      1
#define RF_FILTER_MATTER   2
#define RF_FILTER_ZIGBEE   3
#define RF_FILTER_NOTABLE  4
#define RF_FILTER_ALL      5
#define RF_FILTER_NODE1    6
#define RF_FILTER_NODES    6

#define RF_FLAG_EVIL_TWIN     (1 << 0)
#define RF_FLAG_OPEN_WIFI     (1 << 1)
#define RF_FLAG_WEAK_CRYPTO   (1 << 2)
#define RF_FLAG_HIDDEN_STRONG (1 << 3)
#define RF_FLAG_WATCHLIST     (1 << 4)
#define RF_FLAG_MATTER        (1 << 5)

typedef struct {
    uint8_t     addr[6];
    uint8_t     kind;        /* RF_KIND_WIFI / BLE / ZIGBEE */
    uint8_t     auth;
    uint8_t     channel;
    uint8_t     flags;
    uint8_t     surv_kind;   /* surv_kind_t */
    uint8_t     source_mask; /* bit 0 = P4 local rig, bit 1..7 = Node 1..7 */
    uint8_t     last_node_id;/* 0 = P4 local rig, 1..8 = external node ID  */
    bool        is_matter;
    int8_t      cur_rssi;
    int8_t      min_rssi;
    int8_t      max_rssi;
    int8_t      prev_rssi;
    int8_t      rssi_hist[RF_HIST_LEN];
    uint8_t     hist_count;
    uint32_t    seen_count;
    uint32_t    first_s;
    uint32_t    last_s;
    char        name[WARDRIVE_NAME_LEN];
    const char *vendor;
} rf_node_t;

typedef struct {
    int8_t  live_w24[14];
    int8_t  peak_w24[14];
    uint8_t cnt_w24[14];
    int8_t  live_w5[16];
    int8_t  peak_w5[16];
    uint8_t cnt_w5[16];
    int8_t  live_zig[16];
    int8_t  peak_zig[16];
    uint8_t cnt_zig[16];
    uint8_t best_ch_24;
    uint8_t best_ch_5g;
    uint8_t best_ch_zig;
} rf_bands_t;

typedef struct {
    const char *vendor;
    uint16_t    count;
} rf_vendor_stat_t;

typedef struct {
    bool     valid;
    uint8_t  surv_kind;
    uint8_t  rf_kind;
    uint8_t  addr[6];
    uint8_t  channel;
    int8_t   rssi;
    uint32_t age_s;
    char     name[WARDRIVE_NAME_LEN];
} rf_surv_hit_t;

typedef struct {
    uint32_t         total_nodes;
    uint32_t         live_nodes;   /* heard within RF_LIVE_WINDOW_S */
    uint32_t         live_wifi;
    uint32_t         live_wifi_5g;
    uint32_t         live_ble;
    uint32_t         live_matter;
    uint32_t         live_zigbee;
    uint32_t         pps;
    uint32_t         open_cnt;
    uint32_t         wep_cnt;
    uint32_t         wpa_cnt;
    uint32_t         wpa2_cnt;
    uint32_t         wpa3_cnt;
    uint32_t         evil_twin_cnt;
    uint32_t         watchlist_cnt;
    uint32_t         hidden_strong_cnt;
    uint32_t         matter_cnt;
    uint32_t         flock_cnt;
    uint32_t         raven_cnt;
    uint32_t         axon_cnt;
    uint32_t         fleet_cnt;
    uint32_t         surv_alert_seq;
    rf_surv_hit_t    latest_surv;
    rf_vendor_stat_t top_vendors[5];
} rf_summary_t;

esp_err_t rf_intel_init(void);
void      rf_intel_reset(void);

void rf_intel_ingest(uint8_t raw_kind, const uint8_t addr[6], const char *name,
                     uint8_t authmode, uint8_t channel, int8_t rssi,
                     bool is_matter);

void rf_intel_ingest_src(uint8_t source_id, uint8_t raw_kind, const uint8_t addr[6],
                         const char *name, uint8_t authmode, uint8_t channel,
                         int8_t rssi, bool is_matter);

void rf_intel_tick_1hz(void);

size_t rf_intel_query(int filter_mode, bool sort_rssi, rf_node_t *out, size_t max);
bool   rf_intel_find(const uint8_t addr[6], uint8_t kind, rf_node_t *out);
void   rf_intel_get_bands(rf_bands_t *out);
void   rf_intel_get_summary(rf_summary_t *out);

esp_err_t rf_intel_export_json(char *saved_name, size_t sz);
