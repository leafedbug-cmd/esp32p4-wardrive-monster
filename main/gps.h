#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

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
