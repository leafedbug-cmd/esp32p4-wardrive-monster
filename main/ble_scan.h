#pragma once
#include "esp_err.h"

/* Starts the NimBLE host (controller runs on the C6 over the hosted VHCI) and
 * begins a continuous passive scan, feeding every advertiser to wardrive.
 * Call after wifi_scan_start(), which brings up the shared C6 link. */
esp_err_t ble_scan_start(void);
