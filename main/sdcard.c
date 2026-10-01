#include "sdcard.h"

#include <string.h>
#include <sys/statvfs.h>

#include "board_config.h"
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"

static const char *TAG = "sdcard";
static sdmmc_card_t *s_card;

/*
 * esp_hosted brings the SDMMC host up for the C6 on slot 1. We must NOT run the
 * global host init/deinit when touching slot 0, or we would reset the radio's
 * bus. These no-op hooks replace the default host lifecycle for our mount.
 */
static esp_err_t host_noop(int slot) { (void)slot; return ESP_OK; }

esp_err_t sdcard_mount(void)
{
    if (s_card) return ESP_OK;

    /* Gate power to the card on. */
    gpio_config_t pwr = {
        .pin_bit_mask = 1ULL << SD_PIN_PWR_EN,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&pwr);
    gpio_set_level(SD_PIN_PWR_EN, 1);

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;       /* 40 MHz high-speed */
    host.init = NULL;                                /* host already up (C6) */
    host.deinit_p = NULL;
    /* Leave the shared host running on unmount. */
    host.flags |= SDMMC_HOST_FLAG_4BIT;

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.clk = SD_PIN_CLK;
    slot.cmd = SD_PIN_CMD;
    slot.d0  = SD_PIN_D0;
    slot.d1  = SD_PIN_D1;
    slot.d2  = SD_PIN_D2;
    slot.d3  = SD_PIN_D3;
    slot.width = 4;

    esp_vfs_fat_sdmmc_mount_config_t mount = {
        .format_if_mount_failed = false,
        .max_files = 4,
        .allocation_unit_size = 16 * 1024,
    };

    /* host.init left NULL above tells the driver we manage the host; use the
     * no-op if the running IDF requires a callable. */
    (void)host_noop;

    esp_err_t err = esp_vfs_fat_sdmmc_mount(SD_MOUNT_POINT, &host, &slot, &mount, &s_card);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "mount failed: %s", esp_err_to_name(err));
        s_card = NULL;
        return err;
    }
    ESP_LOGI(TAG, "mounted %s (%llu MB)", SD_MOUNT_POINT,
             ((uint64_t)s_card->csd.capacity * s_card->csd.sector_size) >> 20);
    return ESP_OK;
}

void sdcard_unmount(void)
{
    if (!s_card) return;
    esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, s_card);
    s_card = NULL;
}

bool sdcard_mounted(void) { return s_card != NULL; }

static uint32_t stat_mb(bool want_free)
{
    if (!s_card) return 0;
    struct statvfs st;
    if (statvfs(SD_MOUNT_POINT, &st) != 0) return 0;
    uint64_t blocks = want_free ? st.f_bfree : st.f_blocks;
    return (uint32_t)((blocks * st.f_frsize) >> 20);
}

uint32_t sdcard_total_mb(void) { return stat_mb(false); }
uint32_t sdcard_free_mb(void)  { return stat_mb(true); }
