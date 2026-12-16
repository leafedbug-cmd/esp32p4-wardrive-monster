#include "wifi_scan.h"

#include <string.h>

#include "esp_hosted.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"           /* esp_wifi_remote provides these on the P4 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "wardrive.h"

static const char *TAG = "wifi_scan";

#define SCAN_SLOT_MAX  64       /* APs pulled per sweep */
static volatile int s_last_count;

static void wifi_scan_task(void *arg)
{
    (void)arg;
    wifi_ap_record_t *recs = malloc(sizeof(wifi_ap_record_t) * SCAN_SLOT_MAX);
    if (!recs) { ESP_LOGE(TAG, "no mem for scan buffer"); vTaskDelete(NULL); return; }

    for (;;) {
        /* Active scan across all 2.4 GHz channels. The C6 does the radio work;
         * these are ordinary esp_wifi calls shimmed over to it. */
        wifi_scan_config_t cfg = {
            .ssid = NULL, .bssid = NULL, .channel = 0,
            .show_hidden = true,
            .scan_type = WIFI_SCAN_TYPE_ACTIVE,
            .scan_time.active = { .min = 80, .max = 160 },
        };
        esp_err_t err = esp_wifi_scan_start(&cfg, true /* block */);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "scan_start: %s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        uint16_t num = SCAN_SLOT_MAX;
        if (esp_wifi_scan_get_ap_records(&num, recs) == ESP_OK) {
            for (int i = 0; i < num; i++) {
                wardrive_log_wifi(recs[i].bssid, (const char *)recs[i].ssid,
                                  recs[i].authmode, recs[i].primary, recs[i].rssi);
            }
            s_last_count = num;
        }
        wardrive_note_sweep();
        vTaskDelay(pdMS_TO_TICKS(250));   /* give the C6 link and UI room */
    }
}

esp_err_t wifi_scan_start(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    int rc = esp_hosted_init();
    if (rc != 0) {
        ESP_LOGE(TAG, "esp_hosted_init failed (%d)", rc);
        return ESP_FAIL;
    }
    esp_hosted_coprocessor_fwver_t ver = {0};
    if (esp_hosted_get_coprocessor_fwversion(&ver) == 0) {
        ESP_LOGI(TAG, "C6 co-processor esp_hosted v%lu.%lu.%lu",
                 (unsigned long)ver.major1, (unsigned long)ver.minor1,
                 (unsigned long)ver.patch1);
    }
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&ic);              /* brings up the hosted link to the C6 */
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init: %s (is the C6 slave firmware current?)",
                 esp_err_to_name(err));
        return err;
    }
    if ((err = esp_wifi_set_mode(WIFI_MODE_STA)) != ESP_OK ||
        (err = esp_wifi_set_storage(WIFI_STORAGE_RAM)) != ESP_OK ||
        (err = esp_wifi_start()) != ESP_OK) {
        ESP_LOGE(TAG, "Wi-Fi bring-up failed: %s", esp_err_to_name(err));
        return err;
    }

    xTaskCreatePinnedToCore(wifi_scan_task, "wifi_scan", 4096, NULL, 4, NULL, 0);
    ESP_LOGI(TAG, "scanning 2.4 GHz band");
    return ESP_OK;
}

int wifi_scan_last_count(void) { return s_last_count; }
