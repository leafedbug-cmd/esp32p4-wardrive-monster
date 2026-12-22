#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t c6_sdio_start(void);
bool      c6_sdio_online(void);
uint32_t  c6_sdio_rx_frames(void);
void      c6_sdio_set_paused(bool paused);
esp_err_t c6_sdio_try_sd_ota(void);
