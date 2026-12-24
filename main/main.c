#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "alpr_db.h"
#include "board_config.h"
#include "c5_link.h"
#include "c6_sdio.h"
#include "display.h"
#include "eth_tools.h"
#include "gps.h"
#include "node_fleet.h"
#include "nrf_link.h"
#include "rf_intel.h"
#include "sdcard.h"
#include "usb_tools.h"
#include "wardrive.h"

static const char *TAG = "main";

void app_main(void)
{
    ESP_LOGI(TAG, "wardrive monster starting");

    /* 0. PSRAM-backed RF intelligence engine (8192 nodes, OUI, decay, audit). */
    node_fleet_init();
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

    /* 7. Ethernet 100M + USB 2.0 OTG Host tools. */
    esp_netif_init();
    esp_event_loop_create_default();
    if (eth_tools_start() != ESP_OK) {
        ESP_LOGW(TAG, "Ethernet tools unavailable");
    }
    if (usb_tools_start() != ESP_OK) {
        ESP_LOGW(TAG, "USB Host tools unavailable");
    }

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
        gps_diag_t gd;
        gps_get_diag(&gd);
        node_hub_status_t hub;
        node_info_t n1, n2, n3, n4, n5;
        node_fleet_get_hub(&hub);
        node_fleet_get_node(1, &n1);
        node_fleet_get_node(2, &n2);
        node_fleet_get_node(3, &n3);
        node_fleet_get_node(4, &n4);
        node_fleet_get_node(5, &n5);
        uint32_t alerts = sum.open_cnt + sum.wep_cnt + sum.evil_twin_cnt + sum.watchlist_cnt;
        ESP_LOGI(TAG, "wifi=%lu(5g=%lu) ble=%lu nodes=%lu pps=%lu open=%lu alerts=%lu seen=%lu sweeps=%lu c6=%lu c5hub=%s n1=%s n2=%s n3=%s n4=%s n5=%s c5=%s(%luB) nrf=%s(%luB) gps=%s(%usat,%udB,%s,%luB) sd_free=%luMB %s",
                 (unsigned long)s.wifi_unique, (unsigned long)s.wifi_5g_unique,
                 (unsigned long)s.ble_unique,
                 (unsigned long)sum.total_nodes, (unsigned long)sum.pps,
                 (unsigned long)sum.open_cnt, (unsigned long)alerts,
                 (unsigned long)s.observations, (unsigned long)s.wifi_sweeps,
                 (unsigned long)c6_sdio_rx_frames(),
                 hub.hub_mode ? "on" : "off",
                 n1.online ? "online" : (n1.ever_seen ? "stale" : "wait"),
                 n2.online ? "online" : (n2.ever_seen ? "stale" : "wait"),
                 n3.online ? "online" : (n3.ever_seen ? "stale" : "wait"),
                 n4.online ? "online" : (n4.ever_seen ? "stale" : "wait"),
                 n5.online ? "online" : (n5.ever_seen ? "stale" : "wait"),
                 c5_link_online() ? "online" : "wait",
                 (unsigned long)c5_link_rx_bytes(),
                 nrf_link_online() ? "online" : "wait",
                 (unsigned long)nrf_link_rx_bytes(),
                 gd.has_fix ? "fix" : (gd.online ? "sky" : "none"),
                 (unsigned)(gd.has_fix ? gd.sats_tracked : gd.sats_in_view),
                 (unsigned)gd.max_snr,
                 gd.antenna[0] ? gd.antenna : "--",
                 (unsigned long)gd.rx_bytes,
                 (unsigned long)sdcard_free_mb(),
                 s.running ? s.file : "(stopped)");
    }
}
