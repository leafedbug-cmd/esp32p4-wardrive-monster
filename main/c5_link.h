#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* Starts the UART2 listener connected to the XIAO ESP32-C5 over the P4's
 * I3C port (GPIO32 TX / GPIO33 RX @ 921600 baud). */
esp_err_t c5_link_start(void);

/* True if a valid frame or heartbeat arrived from the C5 within the last 30 s. */
bool c5_link_online(void);

/* Copies the sweep counters reported by the C5 co-processor. */
void c5_link_stats(uint32_t *wifi5_sweeps, uint32_t *z154_sweeps);

/* Total raw UART bytes received from the C5 since boot. */
uint32_t c5_link_rx_bytes(void);
