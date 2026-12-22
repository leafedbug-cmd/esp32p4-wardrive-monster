#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef struct {
    bool     connected;
    uint8_t  addr;
    uint16_t vid;
    uint16_t pid;
    uint8_t  dev_class;
    uint8_t  dev_subclass;
    uint8_t  dev_proto;
    uint8_t  speed;          /* 0=LS, 1=FS, 2=HS */
    uint16_t max_power_ma;
    uint8_t  num_ifaces;
    bool     has_hid;
    bool     has_msc;
    bool     has_cdc;
    bool     badusb_warn;
    char     cls_label[24];
    char     mfr[40];
    char     product[40];
    char     serial[32];
} usb_dev_info_t;

typedef struct {
    bool           host_ready;
    uint32_t       plug_events;
    usb_dev_info_t dev;
} usb_status_t;

esp_err_t usb_tools_start(void);
void      usb_tools_get_status(usb_status_t *out);
void      usb_tools_cycle_port(void);
