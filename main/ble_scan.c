#include "ble_scan.h"

#include <string.h>

#include "esp_log.h"
#include "nvs_flash.h"
#include "wardrive.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"

static const char *TAG = "ble_scan";

/* NimBLE gives addresses little-endian (LSB first); WiGLE/printed MACs are
 * MSB first, so reverse before logging. */
static void addr_to_msb(const uint8_t le[6], uint8_t out[6])
{
    for (int i = 0; i < 6; i++) out[i] = le[5 - i];
}

/* Pull a human-readable name out of the advertisement, if present. */
static void name_from_adv(const uint8_t *data, uint8_t len, char *out, size_t sz)
{
    out[0] = '\0';
    int i = 0;
    while (i + 1 < len) {
        uint8_t flen = data[i];
        if (flen == 0 || i + 1 + flen > len) break;
        uint8_t type = data[i + 1];
        if (type == 0x08 || type == 0x09) {       /* shortened / complete name */
            uint8_t n = flen - 1;
            if (n >= sz) n = sz - 1;
            memcpy(out, &data[i + 2], n);
            out[n] = '\0';
            return;
        }
        i += 1 + flen;
    }
}

static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    if (event->type != BLE_GAP_EVENT_DISC) return 0;

    uint8_t mac[6];
    addr_to_msb(event->disc.addr.val, mac);

    char name[40] = "";
    if (event->disc.length_data && event->disc.data) {
        name_from_adv(event->disc.data, event->disc.length_data, name, sizeof(name));
    }
    wardrive_log_ble(mac, name, event->disc.rssi);
    return 0;
}

static void start_discovery(void)
{
    uint8_t own_addr_type;
    if (ble_hs_id_infer_auto(0, &own_addr_type) != 0) {
        ESP_LOGE(TAG, "no BLE address");
        return;
    }
    struct ble_gap_disc_params p = {
        .itvl = 0,            /* default scan interval */
        .window = 0,
        .filter_policy = 0,
        .limited = 0,
        .passive = 1,         /* passive: just listen to advertisements */
        .filter_duplicates = 0,
    };
    int rc = ble_gap_disc(own_addr_type, BLE_HS_FOREVER, &p, gap_event, NULL);
    if (rc != 0) ESP_LOGE(TAG, "ble_gap_disc rc=%d", rc);
    else         ESP_LOGI(TAG, "scanning BLE advertisements");
}

static void on_sync(void) { ble_hs_util_ensure_addr(0); start_discovery(); }
static void on_reset(int reason) { ESP_LOGW(TAG, "BLE reset, reason=%d", reason); }

static void host_task(void *param)
{
    (void)param;
    nimble_port_run();                 /* returns only at nimble_port_stop() */
    nimble_port_freertos_deinit();
}

esp_err_t ble_scan_start(void)
{
    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init: %s (C6 slave must expose BT-over-VHCI)",
                 esp_err_to_name(err));
        return err;
    }
    ble_hs_cfg.sync_cb  = on_sync;
    ble_hs_cfg.reset_cb = on_reset;
    nimble_port_freertos_init(host_task);
    return ESP_OK;
}
