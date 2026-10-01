#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

/*
 * WiGLE-compatible CSV logger. Both the Wi-Fi scan task and the BLE scan task
 * feed every sighting in here; it de-duplicates by MAC and appends newly seen
 * radios to a file on the microSD card.
 *
 * The board has no GPS and no battery-backed RTC, so each row carries a
 * boot-relative timestamp and zeroed lat/lon. The column layout is the WiGLE
 * CSV format, so dropping in a GPS module later means filling fields that
 * already exist instead of rewriting the log.
 */

typedef struct {
    uint32_t wifi_unique;    /* distinct BSSIDs logged                  */
    uint32_t ble_unique;     /* distinct BLE addresses logged           */
    uint32_t observations;   /* every sighting, including repeats        */
    uint32_t wifi_sweeps;    /* completed 2.4 GHz channel sweeps         */
    uint32_t dropped;        /* seen but not logged (table full / SD err)*/
    uint32_t elapsed_s;      /* seconds since logging started            */
    char     file[40];       /* basename on the card, empty until started*/
    bool      running;
    bool      sd_error;
} wardrive_stats_t;

/* Opens a fresh timestamped CSV on the card and begins accepting rows.
 * Returns ESP_ERR_INVALID_STATE if the card is not mounted. */
esp_err_t wardrive_start(void);

/* Flushes and closes the log. Safe to call when not running. */
esp_err_t wardrive_stop(void);

bool wardrive_running(void);
wardrive_stats_t wardrive_get_stats(void);

/* One Wi-Fi AP sighting. bssid is MSB-first (printed MAC order). */
esp_err_t wardrive_log_wifi(const uint8_t bssid[6], const char *ssid,
                            uint8_t authmode, uint8_t channel, int8_t rssi);

/* One BLE advertiser sighting. addr is MSB-first. name may be NULL/empty. */
esp_err_t wardrive_log_ble(const uint8_t addr[6], const char *name, int8_t rssi);

/* Call once per completed Wi-Fi channel sweep, for the stats counter. */
void wardrive_note_sweep(void);

/* ---- Live feed for the UI ---------------------------------------------- */

#define WARDRIVE_NAME_LEN   33
#define WARDRIVE_FEED_MAX   24   /* most recent discoveries kept for display */
#define WARDRIVE_ACT_MAX    48   /* sweeps of activity history for the graph */
#define WARDRIVE_RSSI_BINS  6    /* -40,-50,-60,-70,-80,weaker               */

typedef struct {
    uint8_t  addr[6];
    char     name[WARDRIVE_NAME_LEN];
    int8_t   rssi;
    uint8_t  channel;
    uint8_t  auth;
    bool     is_ble;
    uint32_t t_s;        /* seconds since logging started */
} wardrive_dev_t;

/* Copies the most recently discovered radios, newest first. Returns the count
 * written (<= max). */
size_t wardrive_recent(wardrive_dev_t *out, size_t max);

/* Bumps every time a new radio is discovered, so the UI can redraw only when
 * something actually changed. */
uint32_t wardrive_seq(void);

/* True exactly once per new discovery, so the speaker can chirp on a hit
 * without polling the whole table. Clears the flag as it reads it. */
bool wardrive_take_hit(void);

/* New-discoveries-per-sweep history, oldest first, for the activity graph. */
size_t wardrive_activity(uint8_t *out, size_t max);

/* Signal-strength histogram of everything logged so far. */
void wardrive_rssi_hist(uint16_t out[WARDRIVE_RSSI_BINS]);

/* Sets the GPS fix that tags every row written from now on. valid=false
 * reverts to zeroed position columns. Thread-safe; the GPS task calls this as
 * fresh fixes arrive. */
void wardrive_set_position(double lat, double lon, double alt_m,
                           double hdop_m, bool valid);

/* True once a valid GPS fix has been set, for the status screen. */
bool wardrive_has_fix(void);
