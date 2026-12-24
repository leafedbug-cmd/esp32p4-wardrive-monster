#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#define ALPR_DB_PATH      "/sdcard/alpr_pois.bin"
#define ALPR_BRAND_FLOCK    1
#define ALPR_BRAND_RAVEN    2
#define ALPR_BRAND_MOTOROLA 3
#define ALPR_BRAND_VIGILANT 4
#define ALPR_BRAND_ALPR     5
#define ALPR_BRAND_AXON     6

typedef struct {
    bool     valid;
    uint32_t poi_idx;       /* index in s_pois for per-POI alert de-dup */
    uint32_t dist_m;
    uint16_t dir_deg;       /* 0..359 camera facing heading, 0xFFFF if unknown */
    uint8_t  brand;
    char     cardinal[4];   /* compass bearing from user to POI: N, NE, E, etc. */
} alpr_nearest_t;

/* Loads /sdcard/alpr_pois.bin into PSRAM, verifying header and CRC32. */
esp_err_t alpr_db_load(void);

/* Returns the number of POIs currently loaded in PSRAM. */
uint32_t alpr_db_count(void);

/* Finds the nearest ALPR POI within 1000 m of (lat, lon). */
bool alpr_db_nearest(double lat, double lon, alpr_nearest_t *out);

/* Human-readable brand label for an ALPR POI brand code. */
const char *alpr_brand_name(uint8_t brand);

/* Starts the UART0 (USB console) SDSTAT / SDPUT 921600-baud file uploader task. */
void alpr_db_start_console_loader(void);
