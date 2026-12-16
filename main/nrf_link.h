#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/* Starts the UART3 listener connected to the Pro Micro nRF52840 over
 * GPIO26 (RX <- TXO P0.06) / GPIO27 (TX -> 017 P0.17) @ 115200 baud. */
esp_err_t nrf_link_start(void);

/* True if a valid frame or heartbeat arrived from the nRF52840 within 10 s. */
bool nrf_link_online(void);

/* Total raw UART bytes received from the nRF52840 since boot. */
uint32_t nrf_link_rx_bytes(void);

/* Copies the BLE 5.0 packet counters reported in the nRF52840 heartbeat. */
void nrf_link_stats(uint32_t *pkts, uint32_t *coded_pkts, uint32_t *ext_pkts);
