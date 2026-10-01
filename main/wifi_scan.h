#pragma once
#include "esp_err.h"

/* Brings up the remote Wi-Fi stack on the C6 and starts a background task that
 * sweeps the 2.4 GHz band forever, feeding every AP it sees to wardrive. Safe
 * to call once at startup. */
esp_err_t wifi_scan_start(void);

/* Count of APs returned by the most recent completed sweep. */
int wifi_scan_last_count(void);
