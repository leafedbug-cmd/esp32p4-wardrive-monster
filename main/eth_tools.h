#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define ETH_MAX_HOSTS 24

typedef struct {
    uint32_t    ip_be;      /* IPv4 address in network byte order */
    uint8_t     mac[6];
    const char *vendor;
} eth_host_t;

typedef struct {
    bool       inited;
    bool       link_up;
    bool       has_ip;
    uint16_t   speed_mbps;
    bool       full_duplex;
    uint8_t    mac[6];
    char       ip[16];
    char       gw[16];
    char       mask[16];
    bool       http_running;
    bool       scan_running;
    bool       ping_running;
    char       ping_summary[48];
    uint8_t    host_count;
    eth_host_t hosts[ETH_MAX_HOSTS];
} eth_status_t;

esp_err_t eth_tools_start(void);
void      eth_tools_get_status(eth_status_t *out);
void      eth_tools_trigger_ping_gw(void);
void      eth_tools_trigger_lan_scan(void);
esp_err_t eth_tools_set_http(bool enable);
