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
    uint32_t wifi_unique;    /* distinct BSSIDs logged (2.4G + 5G)      */
    uint32_t wifi_5g_unique; /* subset of wifi_unique on ch > 14 (5 GHz) */
    uint32_t ble_unique;     /* distinct BLE addresses logged           */
    uint32_t matter_unique;  /* distinct BLE advertisers flagged Matter  */
    uint32_t zigbee_unique;  /* distinct 802.15.4/Zigbee nodes logged    */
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
esp_err_t wardrive_log_wifi_src(uint8_t source_id, const uint8_t bssid[6],
                                const char *ssid, uint8_t authmode,
                                uint8_t channel, int8_t rssi);

/* One BLE advertiser sighting. addr is MSB-first. name may be NULL/empty.
 * is_matter flags advertisers carrying the Matter commissioning service. */
esp_err_t wardrive_log_ble(const uint8_t addr[6], const char *name, int8_t rssi,
                           bool is_matter);
esp_err_t wardrive_log_ble_src(uint8_t source_id, const uint8_t addr[6],
                               const char *name, int8_t rssi, bool is_matter);

/* One IEEE 802.15.4 / Zigbee sighting from the C5 co-processor. */
esp_err_t wardrive_log_zigbee(const uint8_t id[6], const char *label,
                              uint8_t channel, int8_t rssi);

/* Call once per completed Wi-Fi channel sweep, for the stats counter. */
void wardrive_note_sweep(void);

/* ---- Live feed for the UI ---------------------------------------------- */

#define WARDRIVE_NAME_LEN     33
#define WARDRIVE_FEED_MAX     48   /* most recent discoveries kept for radar   */
#define WARDRIVE_TAB_FEED_MAX 12   /* per-protocol list capacity for UI tabs   */
#define WARDRIVE_ACT_MAX      48   /* sweeps of activity history for the graph */
#define WARDRIVE_RSSI_BINS    6    /* -40,-50,-60,-70,-80,weaker               */

typedef enum {
    WARDRIVE_KIND_WIFI   = 0,
    WARDRIVE_KIND_BLE    = 1,
    WARDRIVE_KIND_MATTER = 2,
    WARDRIVE_KIND_ZIGBEE = 3,
} wardrive_kind_t;

typedef struct {
    uint8_t  wifi24_cnt[14];    /* unique AP count on 2.4G ch 1..14 */
    int8_t   wifi24_peak[14];   /* strongest RSSI (-100 if empty)   */
    uint8_t  wifi5_cnt[16];     /* unique AP count across 16 5G bins */
    int8_t   wifi5_peak[16];    /* strongest RSSI (-100 if empty)   */
    uint8_t  zig_cnt[16];       /* 802.15.4 ch 11..26 activity cnt  */
    int8_t   zig_peak[16];      /* strongest RSSI (-100 if empty)   */
    uint16_t ble_near;          /* BLE rssi >= -60                  */
    uint16_t ble_mid;           /* BLE -78 <= rssi < -60            */
    uint16_t ble_far;           /* BLE rssi < -78                   */
} wardrive_spectrum_t;

typedef struct {
    uint8_t  addr[6];
    char     name[WARDRIVE_NAME_LEN];
    int8_t   rssi;
    uint8_t  channel;
    uint8_t  auth;
    bool     is_ble;
    bool     is_matter;  /* BLE advertiser carrying the Matter service UUID */
    bool     is_zigbee;  /* IEEE 802.15.4 / Zigbee sighting from C5         */
    uint32_t t_s;        /* seconds since logging started */
} wardrive_dev_t;

/* Copies the most recently discovered radios, newest first. Returns the count
 * written (<= max). */
size_t wardrive_recent(wardrive_dev_t *out, size_t max);

/* Copies newest-first per-protocol discoveries so high-volume Wi-Fi/BLE
 * sightings never evict Matter or Zigbee cards from their dedicated tabs. */
size_t wardrive_recent_kind(wardrive_kind_t kind, wardrive_dev_t *out, size_t max);

/* Snapshot of live channel/band occupancy and peak RSSI for spectrum views. */
void   wardrive_get_spectrum(wardrive_spectrum_t *out);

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

/* Sets the GPS UTC clock anchor from NMEA RMC date+time so CSV FirstSeen rows
 * carry real UTC timestamps instead of the boot-relative 2000-01-01 fallback. */
void wardrive_set_utc(int year, int month, int day, int hour, int min, int sec);

/* True once a valid GPS fix has been set, for the status screen. */
bool wardrive_has_fix(void);

/* Copies the current valid GPS position, returning false if no fix is active. */
bool wardrive_get_position(double *lat, double *lon);

/* Appends a persistent surveillance/ALPR alert row to /sdcard/alerts.csv. */
void wardrive_log_alert(const char *category, const char *detail, int metric);
