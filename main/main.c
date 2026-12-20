#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "alpr_db.h"
#include "board_config.h"
#include "c5_link.h"
#include "c6_sdio.h"
#include "display.h"
#include "gps.h"
#include "nrf_link.h"
#include "rf_intel.h"
#include "sdcard.h"
#include "wardrive.h"

static const char *TAG = "main";

void app_main(void)
{
    ESP_LOGI(TAG, "wardrive monster starting");

    /* 0. PSRAM-backed RF intelligence engine (4096 nodes, OUI, decay, audit). */
    if (rf_intel_init() != ESP_OK) {
        ESP_LOGW(TAG, "RF intel init failed");
    }

    /* 1. GPS tagging (optional; rows log with zeroed position until a fix). */
    gps_start();

    /* 2. XIAO ESP32-C5 co-processor over UART2 on the I3C port pins. */
    if (c5_link_start() != ESP_OK) {
        ESP_LOGW(TAG, "C5 UART2 link init failed");
    }

    /* 2b. Pro Micro nRF52840 BLE 5.0 co-processor over UART3 (GPIO26/27). */
    if (nrf_link_start() != ESP_OK) {
        ESP_LOGW(TAG, "nRF UART3 link init failed");
    }

    /* 3. Touchscreen UI (~0.6 s) before radio bring-up. */
    if (display_start() != ESP_OK) {
        ESP_LOGW(TAG, "display unavailable -- running headless");
    }

    /* 4. Direct ESSL SDIO link to the onboard C6 scanner on Slot 1. */
    if (c6_sdio_start() != ESP_OK) {
        ESP_LOGE(TAG, "C6 SDIO link failed");
    }

    /* 5. microSD on Slot 0, sharing the SDMMC controller. */
    if (sdcard_mount() != ESP_OK) {
        ESP_LOGE(TAG, "no SD card -- logging disabled until one is inserted");
    } else {
        alpr_db_load();
    }
    alpr_db_start_console_loader();

    /* 6. Begin logging immediately so a headless boot still captures. The
     *    START/STOP button on the screen toggles it afterwards. */
    if (sdcard_mounted()) wardrive_start();

    ESP_LOGI(TAG, "up: scanning C6 SDIO + C5 UART2, logging to %s", SD_MOUNT_POINT);

    /* Periodic 1 Hz intel decay + 10 s telemetry summary. */
    uint32_t ticks = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(1000));
        rf_intel_tick_1hz();
        if (++ticks % 10 != 0) continue;

        wardrive_stats_t s = wardrive_get_stats();
        rf_summary_t sum;
        rf_intel_get_summary(&sum);
        uint32_t alerts = sum.open_cnt + sum.wep_cnt + sum.evil_twin_cnt + sum.watchlist_cnt;
        ESP_LOGI(TAG, "wifi=%lu(5g=%lu) ble=%lu(mtr=%lu) zig=%lu nodes=%lu pps=%lu open=%lu alerts=%lu seen=%lu sweeps=%lu c6_rx=%lu c5=%s(%luB) nrf=%s(%luB) gps=%s(%usat,%luB) sd_free=%luMB %s",
                 (unsigned long)s.wifi_unique, (unsigned long)s.wifi_5g_unique,
                 (unsigned long)s.ble_unique, (unsigned long)s.matter_unique,
                 (unsigned long)s.zigbee_unique,
                 (unsigned long)sum.total_nodes, (unsigned long)sum.pps,
                 (unsigned long)sum.open_cnt, (unsigned long)alerts,
                 (unsigned long)s.observations, (unsigned long)s.wifi_sweeps,
                 (unsigned long)c6_sdio_rx_frames(),
                 c5_link_online() ? "online" : "wait",
                 (unsigned long)c5_link_rx_bytes(),
                 nrf_link_online() ? "online" : "wait",
                 (unsigned long)nrf_link_rx_bytes(),
                 wardrive_has_fix() ? "fix" : (gps_online() ? "sky" : "none"),
                 (unsigned)(wardrive_has_fix() ? gps_sats_tracked() : gps_sats_in_view()),
                 (unsigned long)gps_rx_bytes(),
                 (unsigned long)sdcard_free_mb(),
                 s.running ? s.file : "(stopped)");
    }
}
