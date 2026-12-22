#pragma once
#include "esp_err.h"

/* Brings up the ST7796S panel + FT6336U touch over SPI/I2C and shows a live
 * wardrive status screen (Wi-Fi/BLE counts, sweeps, GPS fix, SD free, uptime).
 * A big START/STOP button toggles logging. Returns an error (and the rest of
 * the firmware keeps logging headless) if the panel fails to init. */
esp_err_t display_start(void);

/* Saves the current RGB565 shadow framebuffer to a 24-bit BMP on SD (thread-safe). */
esp_err_t display_save_screenshot(const char *path);

/* Requests switching the active UI tab on the next LVGL tick (thread-safe). */
void display_request_tab(int idx);
