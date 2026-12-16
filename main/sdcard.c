#include "sdcard.h"

#include <string.h>

#include "board_config.h"
#include "driver/sdmmc_host.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"
#include "sdmmc_cmd.h"

static const char *TAG = "sdcard";
static sdmmc_card_t *s_card;

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
/*
 * From IDF 6.0 the SDMMC host controller can only be created once, and
 * esp_hosted already creates it for the C6 link before app_main runs. Handing
 * the mount no-op init/deinit hooks lets the card on slot 0 share that
 * controller instead of failing with "no available sd host controller".
 *
 * They must be real functions: the driver calls host.init unconditionally, so
 * leaving it NULL faults on a jump to address 0.
 */
static esp_err_t sdmmc_host_init_noop(void)   { return ESP_OK; }
static esp_err_t sdmmc_host_deinit_noop(void) { return ESP_OK; }
#endif

esp_err_t sdcard_mount(void)
{
    if (s_card) return ESP_OK;

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    host.init = &sdmmc_host_init_noop;
    host.deinit = &sdmmc_host_deinit_noop;
#endif
    /*
     * The card sits on the P4's IOMUXed slot 0 pins. The default macro picks
     * slot 1, which still reaches them through the GPIO matrix, but slot 1 is
     * wired to the ESP32-C6 and is claimed by esp_hosted for Wi-Fi/BLE.
     */
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;

    /* Slot 0's card IO rail is fed from on-chip LDO channel 4 on ESP32-P4. */
    sd_pwr_ctrl_ldo_config_t ldo_cfg = { .ldo_chan_id = 4 };
    sd_pwr_ctrl_handle_t pwr = NULL;
    if (sd_pwr_ctrl_new_on_chip_ldo(&ldo_cfg, &pwr) == ESP_OK) {
        host.pwr_ctrl_handle = pwr;
    } else {
        ESP_LOGW(TAG, "SD LDO chan 4 init failed; continuing without pwr_ctrl");
    }

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 4;
    slot.clk = SD_PIN_CLK;
    slot.cmd = SD_PIN_CMD;
    slot.d0  = SD_PIN_D0;
    slot.d1  = SD_PIN_D1;
    slot.d2  = SD_PIN_D2;
    slot.d3  = SD_PIN_D3;
    /* Without these the data-line read during card identification (ACMD51 /
     * send_scr) times out. */
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;

    esp_vfs_fat_sdmmc_mount_config_t mount = {
        .format_if_mount_failed = false,
        .max_files = 8,
        .allocation_unit_size = 16 * 1024,
    };

    esp_err_t err = esp_vfs_fat_sdmmc_mount(SD_MOUNT_POINT, &host, &slot, &mount, &s_card);
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(6, 0, 0)
    if (err != ESP_OK) {
        /* If esp_hosted_init() failed earlier and did not create the shared
         * SDMMC controller, retry once using the default init/deinit hooks. */
        sdmmc_host_t dflt = SDMMC_HOST_DEFAULT();
        host.init = dflt.init;
        host.deinit = dflt.deinit;
        err = esp_vfs_fat_sdmmc_mount(SD_MOUNT_POINT, &host, &slot, &mount, &s_card);
    }
#endif
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "mount failed: %s", esp_err_to_name(err));
        s_card = NULL;
        return err;
    }

    ESP_LOGI(TAG, "mounted %s: %s, %.2f GiB", SD_MOUNT_POINT, s_card->cid.name,
             (double)((uint64_t)s_card->csd.capacity * s_card->csd.sector_size)
                 / (1024.0 * 1024.0 * 1024.0));
    return ESP_OK;
}

void sdcard_unmount(void)
{
    if (!s_card) return;
    esp_vfs_fat_sdcard_unmount(SD_MOUNT_POINT, s_card);
    s_card = NULL;
}

bool sdcard_mounted(void) { return s_card != NULL; }

/* statvfs() returns zeros for FATFS here; esp_vfs_fat_info is the supported way. */
static uint32_t stat_mb(bool want_free)
{
    if (!s_card) return 0;
    uint64_t total = 0, freeb = 0;
    if (esp_vfs_fat_info(SD_MOUNT_POINT, &total, &freeb) != ESP_OK) return 0;
    return (uint32_t)((want_free ? freeb : total) >> 20);
}

uint32_t sdcard_total_mb(void) { return stat_mb(false); }
uint32_t sdcard_free_mb(void)  { return stat_mb(true); }
