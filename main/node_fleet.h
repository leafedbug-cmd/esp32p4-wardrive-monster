#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "node_proto.h"

#define NODE_ONLINE_TIMEOUT_US 12000000LL

typedef struct {
    bool     hub_mode;          /* true once a C6_MSG_HUB_HB or NODE_* frame arrived */
    bool     online;
    uint8_t  hub_channel;
    uint8_t  active_nodes_mask;
    uint8_t  hub_mac[6];
    uint32_t uptime_s;
    uint32_t espnow_rx_pkts;
    uint32_t obs_forwarded;
    uint32_t sdio_drops;
    uint32_t last_seen_age_s;
} node_hub_status_t;

typedef struct {
    uint8_t  node_id;
    bool     ever_seen;
    bool     online;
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
    uint32_t last_seen_age_s;
} node_info_t;

void    node_fleet_init(void);
void    node_fleet_on_hub_hb(const c6_hub_hb_t *hb);
/* Returns true if the node's sweep counter advanced since the previous HB. */
bool    node_fleet_on_node_hb(const c6_node_hb_t *hb);
void    node_fleet_on_node_obs(uint8_t node_id, int8_t link_rssi, uint8_t kind);

void    node_fleet_get_hub(node_hub_status_t *out);
void    node_fleet_get_node(uint8_t node_id, node_info_t *out);
uint8_t node_fleet_online_count(void);
