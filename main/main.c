#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ble_scan.h"
#include "board_config.h"
#include "display.h"
#include "gps.h"
#include "sdcard.h"
#include "wardrive.h"
#include "wifi_scan.h"

static const char *TAG = "main";

void app_main(void)
{
    ESP_LOGI(TAG, "wardrive monster starting");

    /* 1. Storage first: the logger needs the card before it can open a file. */
    if (sdcard_mount() != ESP_OK) {
        ESP_LOGE(TAG, "no SD card -- logging disabled until one is inserted");
    }

    /* 2. Radio link to the C6: Wi-Fi scanning, then BLE on the same link. */
    if (wifi_scan_start() == ESP_OK) {
        ble_scan_start();
    } else {
        ESP_LOGE(TAG, "C6 Wi-Fi link failed -- check slave firmware");
    }

    /* 3. GPS tagging (optional; rows log with zeroed position until a fix). */
    gps_start();

    /* 4. Touchscreen UI. If the panel fails, everything else still logs. */
    if (display_start() != ESP_OK) {
        ESP_LOGW(TAG, "display unavailable -- running headless");
    }

    /* 5. Begin logging immediately so a headless boot still captures. The
     *    START/STOP button on the screen toggles it afterwards. */
    if (sdcard_mounted()) wardrive_start();

    ESP_LOGI(TAG, "up: scanning Wi-Fi + BLE, logging to %s", SD_MOUNT_POINT);

    /* Periodic summary so a headless run (no screen) is still observable. */
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(10000));
        wardrive_stats_t s = wardrive_get_stats();
        ESP_LOGI(TAG, "wifi=%lu ble=%lu seen=%lu sweeps=%lu gps=%s sd_free=%luMB %s",
                 (unsigned long)s.wifi_unique, (unsigned long)s.ble_unique,
                 (unsigned long)s.observations, (unsigned long)s.wifi_sweeps,
                 wardrive_has_fix() ? "fix" : "none",
                 (unsigned long)sdcard_free_mb(),
                 s.running ? s.file : "(stopped)");
    }
}
