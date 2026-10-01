#pragma once
#include <stdbool.h>
#include "esp_err.h"

/* Powers and mounts the microSD card in the P4's onboard SDMMC slot (slot 0,
 * 4-bit) at SD_MOUNT_POINT. The C6 radio owns SDMMC slot 1, so this must stay
 * on slot 0 and must not tear down the shared host when (un)mounting. */
esp_err_t sdcard_mount(void);
void       sdcard_unmount(void);
bool       sdcard_mounted(void);

/* Capacity / free space in megabytes, 0 if unmounted. */
uint32_t sdcard_total_mb(void);
uint32_t sdcard_free_mb(void);
