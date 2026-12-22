#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t  node_id;
    uint8_t  hub_ch;
    bool     hub_locked;
    int8_t   hub_rssi;
    uint8_t  cur_ch;
    uint32_t wifi_2g;
    uint32_t wifi_5g;
    uint32_t ble_devs;
    uint32_t sweeps;
    uint32_t tx_pkts;
    uint32_t drops;
    char     last_hdr[24];
    char     last_name[24];
} sh1107_hud_data_t;

bool sh1107_hud_init(uint8_t default_sda, uint8_t default_scl, uint8_t rotation);
void sh1107_hud_set_rotation(uint8_t rotation);
uint8_t sh1107_hud_get_rotation(void);
bool sh1107_hud_available(void);
bool sh1107_hud_render(const sh1107_hud_data_t *data);
