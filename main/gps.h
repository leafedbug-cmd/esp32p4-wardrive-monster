#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#define GPS_RAW_LINE_MAX 112

typedef struct {
    bool     online;
    bool     has_fix;
    int      rx_pin;
    int      baud;
    uint32_t rx_bytes;
    uint32_t gga_cnt;
    uint32_t rmc_cnt;
    uint32_t gsv_cnt;
    uint32_t txt_cnt;
    uint32_t bad_cksum;
    uint8_t  fix_qual;
    uint8_t  sats_tracked;
    uint8_t  sats_in_view;
    uint8_t  sats_with_snr;
    uint8_t  max_snr;
    double   hdop;
    double   alt_m;
    double   lat;
    double   lon;
    /* Up to 12 best satellites currently in view (sorted or packed across constellations) */
    uint8_t  sat_cnt;
    uint8_t  sat_prn[12];
    uint8_t  sat_snr[12];
    char     sat_sys[12]; /* 'G'=GPS, 'B'=BeiDou, 'R'=GLONASS, 'E'=Galileo, 'N'=GNSS */
    char     antenna[24];
} gps_diag_t;

/* Opens the GPS UART and starts a task that parses NMEA sentences and pushes
 * each valid fix into wardrive_set_position(). Works with standard NMEA
 * receivers (u-blox NEO-6M/7M/8M, ATGM336H, and compatibles). */
esp_err_t gps_start(void);

/* True when valid checksummed NMEA sentences arrived within the last 5 s
 * (even before an outdoor satellite position fix is acquired). */
bool gps_online(void);

/* Total UART bytes received on the GPS UART since boot. */
uint32_t gps_rx_bytes(void);

/* Satellites used in fix (from GGA) and total satellites in view (from GSV). */
uint8_t gps_sats_tracked(void);
uint8_t gps_sats_in_view(void);

/* Satellites with nonzero SNR and peak SNR (dB-Hz) from recent GSV sentences. */
uint8_t gps_sats_with_snr(void);
uint8_t gps_max_snr(void);

/* Copies the last reported antenna status string (empty if none reported). */
void gps_antenna_status(char *out, size_t sz);

/* Snapshots all live GPS diagnostics. */
void gps_get_diag(gps_diag_t *out);

/* Copies up to max_lines most recent raw NMEA lines (oldest first). */
size_t gps_copy_raw_lines(char out[][GPS_RAW_LINE_MAX], size_t max_lines);
