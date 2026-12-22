#include "node_fleet.h"

#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

typedef struct {
    bool     hub_mode;
    uint8_t  hub_channel;
    uint8_t  active_nodes_mask;
    uint8_t  hub_mac[6];
    uint32_t uptime_s;
    uint32_t espnow_rx_pkts;
    uint32_t obs_forwarded;
    uint32_t sdio_drops;
    int64_t  last_seen_us;
} hub_rec_t;

typedef struct {
    bool     ever_seen;
    int8_t   link_rssi;
    uint8_t  cur_ch;
    uint8_t  node_flags;
    uint8_t  node_mac[6];
    uint32_t uptime_s;
    uint32_t wifi_aps;
    uint32_t ble_devs;
    uint32_t sweeps;
    uint32_t tx_pkts;
    uint32_t drops;
    uint32_t rx_obs;
    int64_t  last_seen_us;
} node_rec_t;

static SemaphoreHandle_t s_lock;
static hub_rec_t         s_hub;
static node_rec_t        s_nodes[WN_MAX_NODES + 1];

static bool lock(void)   { return s_lock && xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE; }
static void unlock(void) { if (s_lock) xSemaphoreGive(s_lock); }

void node_fleet_init(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
    }
    if (lock()) {
        memset(&s_hub, 0, sizeof(s_hub));
        memset(s_nodes, 0, sizeof(s_nodes));
        unlock();
    }
}

void node_fleet_on_hub_hb(const c6_hub_hb_t *hb)
{
    if (!hb || !lock()) return;
    s_hub.hub_mode          = true;
    s_hub.hub_channel       = hb->hub_channel;
    s_hub.active_nodes_mask = hb->active_nodes_mask;
    memcpy(s_hub.hub_mac, hb->hub_mac, 6);
    s_hub.uptime_s          = hb->uptime_s;
    s_hub.espnow_rx_pkts    = hb->espnow_rx_pkts;
    s_hub.obs_forwarded     = hb->obs_forwarded;
    s_hub.sdio_drops        = hb->sdio_drops;
    s_hub.last_seen_us      = esp_timer_get_time();
    unlock();
}

bool node_fleet_on_node_hb(const c6_node_hb_t *hb)
{
    if (!hb || hb->node_id < 1 || hb->node_id > WN_MAX_NODES || !lock()) return false;
    int64_t now_us = esp_timer_get_time();
    s_hub.hub_mode = true;
    s_hub.last_seen_us = now_us;

    node_rec_t *n = &s_nodes[hb->node_id];
    bool sweep_advanced = (n->ever_seen && hb->sweeps > n->sweeps) ||
                          (!n->ever_seen && hb->sweeps > 0);
    n->ever_seen    = true;
    n->link_rssi    = hb->link_rssi;
    n->cur_ch       = hb->cur_ch;
    n->node_flags   = hb->node_flags;
    memcpy(n->node_mac, hb->node_mac, 6);
    n->uptime_s     = hb->uptime_s;
    n->wifi_aps     = hb->wifi_aps;
    n->ble_devs     = hb->ble_devs;
    n->sweeps       = hb->sweeps;
    n->tx_pkts      = hb->tx_pkts;
    n->drops        = hb->drops;
    n->last_seen_us = now_us;
    unlock();
    return sweep_advanced;
}

void node_fleet_on_node_obs(uint8_t node_id, int8_t link_rssi, uint8_t kind)
{
    (void)kind;
    if (node_id < 1 || node_id > WN_MAX_NODES || !lock()) return;
    int64_t now_us = esp_timer_get_time();
    s_hub.hub_mode = true;
    s_hub.last_seen_us = now_us;

    node_rec_t *n = &s_nodes[node_id];
    n->ever_seen    = true;
    n->link_rssi    = link_rssi;
    n->rx_obs++;
    n->last_seen_us = now_us;
    unlock();
}

void node_fleet_get_hub(node_hub_status_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!lock()) return;
    int64_t now_us = esp_timer_get_time();
    out->hub_mode          = s_hub.hub_mode;
    out->online            = s_hub.hub_mode && s_hub.last_seen_us > 0 &&
                             (now_us - s_hub.last_seen_us) < NODE_ONLINE_TIMEOUT_US;
    out->hub_channel       = s_hub.hub_channel;
    out->active_nodes_mask = s_hub.active_nodes_mask;
    memcpy(out->hub_mac, s_hub.hub_mac, 6);
    out->uptime_s          = s_hub.uptime_s;
    out->espnow_rx_pkts    = s_hub.espnow_rx_pkts;
    out->obs_forwarded     = s_hub.obs_forwarded;
    out->sdio_drops        = s_hub.sdio_drops;
    if (s_hub.last_seen_us > 0 && now_us >= s_hub.last_seen_us) {
        out->last_seen_age_s = (uint32_t)((now_us - s_hub.last_seen_us) / 1000000LL);
    }
    unlock();
}

void node_fleet_get_node(uint8_t node_id, node_info_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->node_id = node_id;
    if (node_id < 1 || node_id > WN_MAX_NODES || !lock()) return;
    int64_t now_us = esp_timer_get_time();
    const node_rec_t *n = &s_nodes[node_id];
    out->ever_seen  = n->ever_seen;
    out->online     = n->ever_seen && n->last_seen_us > 0 &&
                      (now_us - n->last_seen_us) < NODE_ONLINE_TIMEOUT_US;
    out->link_rssi  = n->link_rssi;
    out->cur_ch     = n->cur_ch;
    out->node_flags = n->node_flags;
    memcpy(out->node_mac, n->node_mac, 6);
    out->uptime_s   = n->uptime_s;
    out->wifi_aps   = n->wifi_aps;
    out->ble_devs   = n->ble_devs;
    out->sweeps     = n->sweeps;
    out->tx_pkts    = n->tx_pkts;
    out->drops      = n->drops;
    out->rx_obs     = n->rx_obs;
    if (n->last_seen_us > 0 && now_us >= n->last_seen_us) {
        out->last_seen_age_s = (uint32_t)((now_us - n->last_seen_us) / 1000000LL);
    }
    unlock();
}

uint8_t node_fleet_online_count(void)
{
    uint8_t cnt = 0;
    if (!lock()) return 0;
    int64_t now_us = esp_timer_get_time();
    for (uint8_t id = 1; id <= WN_MAX_NODES; id++) {
        if (s_nodes[id].ever_seen && s_nodes[id].last_seen_us > 0 &&
            (now_us - s_nodes[id].last_seen_us) < NODE_ONLINE_TIMEOUT_US) {
            cnt++;
        }
    }
    unlock();
    return cnt;
}
