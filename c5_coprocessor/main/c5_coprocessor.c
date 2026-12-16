#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_ieee802154.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"

static const char *TAG = "c5_coproc";

/* XIAO ESP32-C5 edge pins wired to Waveshare ESP32-P4 I3C port (UART2). */
#define C5_UART_NUM      UART_NUM_1
#define C5_UART_TX_PIN   GPIO_NUM_11  /* XIAO D6 -> P4 GPIO33 (RX) */
#define C5_UART_RX_PIN   GPIO_NUM_12  /* XIAO D7 <- P4 GPIO32 (TX) */
#define C5_UART_BAUD     921600

#define XIAO_LED_GPIO    GPIO_NUM_27  /* active-low user LED ("L") */
#define WIFI_SCAN_MAX    64
#define Z154_Q_LEN       24
#define Z154_DWELL_MS    80
#define BLE_Q_LEN        32
#define BLE_SWEEP_MS     3000

#define MATTER_UUID_LO   0xF6
#define MATTER_UUID_HI   0xFF

typedef struct {
    uint8_t len;
    uint8_t ch;
    int8_t  rssi;
    uint8_t data[32];
} z154_pkt_t;

typedef struct {
    uint8_t mac[6];
    int8_t  rssi;
    bool    matter;
    char    name[33];
} ble_pkt_t;

static QueueHandle_t      s_z154_q;
static QueueHandle_t      s_ble_q;
static SemaphoreHandle_t  s_ble_sync_sem;
static volatile bool      s_ble_ready;
static wifi_ap_record_t  *s_wifi_recs;
static uint32_t           s_wifi5_sweeps;
static uint32_t           s_z154_sweeps;
static uint32_t           s_ble_sweeps;

static void uart_send_line(const char *line)
{
    if (!line || !*line) return;
    uart_write_bytes(C5_UART_NUM, line, strlen(line));
}

static void blink_led(int ms)
{
    gpio_set_level(XIAO_LED_GPIO, 0); /* active low */
    vTaskDelay(pdMS_TO_TICKS(ms));
    gpio_set_level(XIAO_LED_GPIO, 1);
}

static void sanitize_field(const uint8_t *in, char *out, size_t out_sz)
{
    size_t o = 0;
    for (size_t i = 0; i < 32 && in[i] != '\0' && o + 1 < out_sz; i++) {
        uint8_t c = in[i];
        if (c == ',' || c == '\r' || c == '\n' || c < 0x20 || c >= 0x7F) {
            out[o++] = ' ';
        } else {
            out[o++] = (char)c;
        }
    }
    out[o] = '\0';
}

/* ---- BLE 5 + Matter (0xFFF6) passive observer ---- */

static void addr_to_msb(const uint8_t le[6], uint8_t out[6])
{
    for (int i = 0; i < 6; i++) out[i] = le[5 - i];
}

static bool adv_has_matter(const uint8_t *data, uint8_t len)
{
    int i = 0;
    while (i + 1 < len) {
        uint8_t flen = data[i];
        if (flen == 0 || i + 1 + flen > len) break;
        uint8_t type = data[i + 1];
        const uint8_t *val = &data[i + 2];
        uint8_t vlen = flen - 1;
        if (type == 0x02 || type == 0x03) {
            for (int j = 0; j + 1 < vlen; j += 2) {
                if (val[j] == MATTER_UUID_LO && val[j + 1] == MATTER_UUID_HI) return true;
            }
        } else if (type == 0x16 && vlen >= 2) {
            if (val[0] == MATTER_UUID_LO && val[1] == MATTER_UUID_HI) return true;
        }
        i += 1 + flen;
    }
    return false;
}

static void name_from_adv(const uint8_t *data, uint8_t len, char *out, size_t sz)
{
    out[0] = '\0';
    int i = 0;
    while (i + 1 < len) {
        uint8_t flen = data[i];
        if (flen == 0 || i + 1 + flen > len) break;
        uint8_t type = data[i + 1];
        if (type == 0x08 || type == 0x09) {
            uint8_t raw[33] = {0};
            uint8_t n = flen - 1;
            if (n >= sizeof(raw)) n = sizeof(raw) - 1;
            memcpy(raw, &data[i + 2], n);
            raw[n] = '\0';
            sanitize_field(raw, out, sz);
            return;
        }
        i += 1 + flen;
    }
}

static int ble_gap_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    if (event->type != BLE_GAP_EVENT_DISC || !s_ble_q) return 0;

    ble_pkt_t pkt = {
        .rssi = event->disc.rssi,
    };
    addr_to_msb(event->disc.addr.val, pkt.mac);
    if (event->disc.length_data > 0 && event->disc.data) {
        pkt.matter = adv_has_matter(event->disc.data, event->disc.length_data);
        name_from_adv(event->disc.data, event->disc.length_data,
                      pkt.name, sizeof(pkt.name));
    }
    xQueueSend(s_ble_q, &pkt, 0);
    return 0;
}

static void ble_on_sync(void)
{
    ble_hs_util_ensure_addr(0);
    s_ble_ready = true;
    if (s_ble_sync_sem) xSemaphoreGive(s_ble_sync_sem);
}

static void ble_on_reset(int reason)
{
    ESP_LOGW(TAG, "BLE reset reason=%d", reason);
}

static void ble_host_task(void *param)
{
    (void)param;
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void emit_ble_packet(const ble_pkt_t *p)
{
    char line[112];
    snprintf(line, sizeof(line), "B,%02X%02X%02X%02X%02X%02X,%d,%d,%s\n",
             p->mac[0], p->mac[1], p->mac[2], p->mac[3], p->mac[4], p->mac[5],
             (int)p->rssi, p->matter ? 1 : 0, p->name);
    uart_send_line(line);
}

static void run_ble_sweep(void)
{
    if (!s_ble_ready) return;

    uint8_t own_addr_type = 0;
    if (ble_hs_id_infer_auto(0, &own_addr_type) != 0) {
        ESP_LOGW(TAG, "BLE addr infer failed");
        return;
    }

    struct ble_gap_disc_params p = {
        .itvl = 0,
        .window = 0,
        .filter_policy = 0,
        .limited = 0,
        .passive = 1,
        .filter_duplicates = 1,
    };
    int rc = ble_gap_disc(own_addr_type, BLE_SWEEP_MS, &p, ble_gap_cb, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "ble_gap_disc rc=%d", rc);
        return;
    }

    uint32_t devs = 0;
    uint32_t mtrs = 0;
    int64_t deadline = esp_timer_get_time() + (int64_t)BLE_SWEEP_MS * 1000;
    while (esp_timer_get_time() < deadline) {
        ble_pkt_t pkt;
        while (xQueueReceive(s_ble_q, &pkt, 0) == pdTRUE) {
            emit_ble_packet(&pkt);
            devs++;
            if (pkt.matter) mtrs++;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    ble_gap_disc_cancel();
    vTaskDelay(pdMS_TO_TICKS(20));

    ble_pkt_t pkt;
    while (xQueueReceive(s_ble_q, &pkt, 0) == pdTRUE) {
        emit_ble_packet(&pkt);
        devs++;
        if (pkt.matter) mtrs++;
    }

    s_ble_sweeps++;
    ESP_LOGI(TAG, "BLE sweep #%lu: %lu devs (%lu matter)",
             (unsigned long)s_ble_sweeps, (unsigned long)devs, (unsigned long)mtrs);
}

/* ---- IEEE 802.15.4 / Zigbee sniffer ---- */

static void IRAM_ATTR on_154_rx_done(uint8_t *frame, esp_ieee802154_frame_info_t *info)
{
    if (frame && info && s_z154_q) {
        uint8_t n = frame[0];
        if (n >= 3) {
            if (n > sizeof(((z154_pkt_t *)0)->data)) {
                n = sizeof(((z154_pkt_t *)0)->data);
            }
            z154_pkt_t pkt = {
                .len = n,
                .ch = info->channel,
                .rssi = info->rssi,
            };
            memcpy(pkt.data, &frame[1], n);
            BaseType_t woken = pdFALSE;
            xQueueSendFromISR(s_z154_q, &pkt, &woken);
            esp_ieee802154_receive_handle_done(frame);
            if (woken == pdTRUE) {
                portYIELD_FROM_ISR();
            }
            return;
        }
    }
    if (frame) {
        esp_ieee802154_receive_handle_done(frame);
    }
}

static void emit_154_packet(const z154_pkt_t *p)
{
    if (p->len < 3) return;
    uint16_t fcf = (uint16_t)p->data[0] | ((uint16_t)p->data[1] << 8);
    uint8_t ftype = fcf & 0x07;
    if (ftype == 2) return; /* skip ACKs (no source address) */

    uint8_t dst_mode = (fcf >> 10) & 0x03;
    uint8_t src_mode = (fcf >> 14) & 0x03;
    bool    pan_comp = ((fcf >> 6) & 0x01) != 0;

    size_t off = 3; /* FCF (2) + Seq (1) */
    uint16_t dst_pan = 0;
    uint16_t src_pan = 0;

    if (dst_mode != 0) {
        if (off + 2 > p->len) return;
        dst_pan = (uint16_t)p->data[off] | ((uint16_t)p->data[off + 1] << 8);
        off += 2;
        size_t dlen = (dst_mode == 2) ? 2 : (dst_mode == 3 ? 8 : 0);
        if (off + dlen > p->len) return;
        off += dlen;
    }

    if (src_mode != 0) {
        if (dst_mode != 0 && pan_comp) {
            src_pan = dst_pan;
        } else {
            if (off + 2 > p->len) return;
            src_pan = (uint16_t)p->data[off] | ((uint16_t)p->data[off + 1] << 8);
            off += 2;
        }
    } else {
        src_pan = dst_pan;
    }

    uint8_t id[6] = {0};
    uint16_t src_short = 0;
    if (src_mode == 3 && off + 8 <= p->len) {
        for (int i = 0; i < 6; i++) {
            id[i] = p->data[off + 7 - i];
        }
    } else if (src_mode == 2 && off + 2 <= p->len) {
        src_short = (uint16_t)p->data[off] | ((uint16_t)p->data[off + 1] << 8);
        id[0] = (uint8_t)(src_pan >> 8);
        id[1] = (uint8_t)(src_pan & 0xFF);
        id[2] = (uint8_t)(src_short >> 8);
        id[3] = (uint8_t)(src_short & 0xFF);
        id[4] = 0x15;
        id[5] = p->ch;
    } else {
        if (src_pan == 0) return;
        id[0] = (uint8_t)(src_pan >> 8);
        id[1] = (uint8_t)(src_pan & 0xFF);
        id[4] = ftype;
        id[5] = p->ch;
    }

    const char *kind = "FR";
    if (ftype == 0) kind = "BCN";
    else if (ftype == 1) kind = "DATA";
    else if (ftype == 3) kind = "CMD";

    char lbl[24];
    if (src_mode == 2) {
        snprintf(lbl, sizeof(lbl), "%s %04X", kind, src_short);
    } else {
        snprintf(lbl, sizeof(lbl), "%s", kind);
    }

    char line[96];
    snprintf(line, sizeof(line), "Z,%02X%02X%02X%02X%02X%02X,%u,%d,%04X,%s\n",
             id[0], id[1], id[2], id[3], id[4], id[5],
             (unsigned)p->ch, (int)p->rssi, (unsigned)src_pan, lbl);
    uart_send_line(line);
}

static void run_wifi5_sweep(void)
{
    if (esp_wifi_start() != ESP_OK) return;
    if (esp_wifi_set_band_mode(WIFI_BAND_MODE_5G_ONLY) != ESP_OK) {
        ESP_LOGW(TAG, "5 GHz band mode failed");
        esp_wifi_stop();
        return;
    }

    wifi_scan_config_t cfg = {
        .ssid = NULL,
        .bssid = NULL,
        .channel = 0,
        .show_hidden = true,
        .scan_type = WIFI_SCAN_TYPE_ACTIVE,
        .scan_time.active = { .min = 60, .max = 120 },
    };

    if (esp_wifi_scan_start(&cfg, true) == ESP_OK) {
        uint16_t num = WIFI_SCAN_MAX;
        if (esp_wifi_scan_get_ap_records(&num, s_wifi_recs) == ESP_OK) {
            char ssid[36];
            char line[128];
            for (uint16_t i = 0; i < num; i++) {
                const wifi_ap_record_t *r = &s_wifi_recs[i];
                sanitize_field(r->ssid, ssid, sizeof(ssid));
                snprintf(line, sizeof(line),
                         "W,%02X%02X%02X%02X%02X%02X,%u,%u,%d,%s\n",
                         r->bssid[0], r->bssid[1], r->bssid[2],
                         r->bssid[3], r->bssid[4], r->bssid[5],
                         (unsigned)r->authmode, (unsigned)r->primary,
                         (int)r->rssi, ssid);
                uart_send_line(line);
            }
            ESP_LOGI(TAG, "5G sweep #%lu: %u APs", (unsigned long)(s_wifi5_sweeps + 1), num);
        }
        s_wifi5_sweeps++;
    }

    esp_wifi_stop();
}

static void run_154_sweep(void)
{
    if (esp_ieee802154_enable() != ESP_OK) return;
    esp_ieee802154_set_promiscuous(true);
    esp_ieee802154_set_rx_when_idle(true);

    uint32_t rx_cnt = 0;
    for (uint8_t ch = 11; ch <= 26; ch++) {
        esp_ieee802154_set_channel(ch);
        esp_ieee802154_receive();
        vTaskDelay(pdMS_TO_TICKS(Z154_DWELL_MS));

        z154_pkt_t pkt;
        while (xQueueReceive(s_z154_q, &pkt, 0) == pdTRUE) {
            emit_154_packet(&pkt);
            rx_cnt++;
        }
    }

    esp_ieee802154_sleep();
    esp_ieee802154_disable();

    z154_pkt_t pkt;
    while (xQueueReceive(s_z154_q, &pkt, 0) == pdTRUE) {
        emit_154_packet(&pkt);
        rx_cnt++;
    }

    s_z154_sweeps++;
    ESP_LOGI(TAG, "802.15.4 sweep #%lu: %lu frames",
             (unsigned long)s_z154_sweeps, (unsigned long)rx_cnt);
}

void app_main(void)
{
    ESP_LOGI(TAG, "XIAO ESP32-C5 5GHz Wi-Fi + BLE 5/Matter + 802.15.4 starting");

    gpio_config_t led = {
        .pin_bit_mask = 1ULL << XIAO_LED_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    gpio_config(&led);
    gpio_set_level(XIAO_LED_GPIO, 1);

    uart_config_t ucfg = {
        .baud_rate = C5_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(C5_UART_NUM, 1024, 2048, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(C5_UART_NUM, &ucfg));
    ESP_ERROR_CHECK(uart_set_pin(C5_UART_NUM, C5_UART_TX_PIN, C5_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    s_wifi_recs    = malloc(sizeof(wifi_ap_record_t) * WIFI_SCAN_MAX);
    s_z154_q       = xQueueCreate(Z154_Q_LEN, sizeof(z154_pkt_t));
    s_ble_q        = xQueueCreate(BLE_Q_LEN, sizeof(ble_pkt_t));
    s_ble_sync_sem = xSemaphoreCreateBinary();
    if (!s_wifi_recs || !s_z154_q || !s_ble_q || !s_ble_sync_sem) {
        ESP_LOGE(TAG, "out of memory");
        return;
    }

    wifi_init_config_t ic = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&ic));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    esp_ieee802154_event_cb_list_t cbs = {
        .rx_done_cb = on_154_rx_done,
    };
    ESP_ERROR_CHECK(esp_ieee802154_event_callback_list_register(cbs));

    if (nimble_port_init() == ESP_OK) {
        ble_hs_cfg.sync_cb  = ble_on_sync;
        ble_hs_cfg.reset_cb = ble_on_reset;
        nimble_port_freertos_init(ble_host_task);
        if (xSemaphoreTake(s_ble_sync_sem, pdMS_TO_TICKS(5000)) != pdTRUE) {
            ESP_LOGW(TAG, "BLE sync timed out");
        }
    } else {
        ESP_LOGW(TAG, "nimble_port_init failed; BLE disabled");
    }

    /* Announce immediately on boot so P4 sees C5 online right away. */
    uart_send_line("HB,0,0,0,0\n");

    for (;;) {
        run_wifi5_sweep();
        run_ble_sweep();
        run_154_sweep();

        uint32_t up_s = (uint32_t)(esp_timer_get_time() / 1000000);
        char hb[64];
        snprintf(hb, sizeof(hb), "HB,%lu,%lu,%lu,%lu\n",
                 (unsigned long)up_s,
                 (unsigned long)s_wifi5_sweeps,
                 (unsigned long)s_z154_sweeps,
                 (unsigned long)s_ble_sweeps);
        uart_send_line(hb);
        blink_led(20);
    }
}
