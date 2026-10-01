#pragma once
#include "esp_err.h"

/* Opens the GPS UART and starts a task that parses NMEA sentences and pushes
 * each valid fix into wardrive_set_position(). Works with any standard 9600-
 * baud NMEA receiver (u-blox NEO-6M/7M/8M and compatibles). */
esp_err_t gps_start(void);
