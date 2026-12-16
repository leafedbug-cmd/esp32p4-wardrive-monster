#include "c6_sdio.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_serial_slave_link/essl_sdio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"
#include "wardrive.h"

static const char *TAG = "c6_sdio";

#define C6_SDIO_CLK_GPIO   GPIO_NUM_18
#define C6_SDIO_CMD_GPIO   GPIO_NUM_19
#define C6_SDIO_D0_GPIO    GPIO_NUM_14
#define C6_SDIO_D1_GPIO    GPIO_NUM_15
#define C6_SDIO_D2_GPIO    GPIO_NUM_16
#define C6_SDIO_D3_GPIO    GPIO_NUM_17
#define C6_RESET_GPIO      GPIO_NUM_54

#define C6_RX_DMA_BYTES    2048
#define C6_ACC_BYTES       1024
#define C6_FRAME_HDR_LEN   10
#define C6_FRAME_TAIL_LEN  4
#define C6_MAX_PLEN        512

static essl_handle_t     s_essl;
static volatile uint32_t s_rx_frames;
static volatile bool     s_paused;
static uint8_t           s_type_logs[256];
static uint8_t           s_last_ch;
static uint32_t          s_wifi_since_sweep;

static void handle_frame(uint8_t type, uint16_t flags, uint16_t seq,
                         const uint8_t *payload, uint16_t plen)
{
    s_rx_frames++;

    if (type == 0x01 && plen >= 13) {
        const uint8_t *bssid = &payload[0];
        uint8_t  ch   = payload[7];
        int8_t   rssi = (int8_t)payload[8];
        uint8_t  auth = payload[9];
        uint8_t  slen = payload[12];
        uint16_t avail = plen - 13;
        if (slen > 32)    slen = 32;
        if (slen > avail) slen = (uint8_t)avail;

        char ssid[33];
        memcpy(ssid, &payload[13], slen);
        ssid[slen] = '\0';

        wardrive_log_wifi(bssid, ssid, auth, ch, rssi);

        if ((ch < s_last_ch && s_wifi_since_sweep > 0) || ++s_wifi_since_sweep >= 20) {
            wardrive_note_sweep();
            s_wifi_since_sweep = 0;
        }
        s_last_ch = ch;
        return;
    }

    if (s_type_logs[type] < 3) {
        s_type_logs[type]++;
        char hex[3 * 32 + 1];
        size_t o = 0;
        uint16_t show = plen < 32 ? plen : 32;
        for (uint16_t i = 0; i < show && o + 3 < sizeof(hex); i++) {
            o += snprintf(hex + o, sizeof(hex) - o, i ? " %02x" : "%02x", payload[i]);
        }
        hex[o] = '\0';
        ESP_LOGI(TAG, "C6 frame type=0x%02x flags=0x%04x seq=%u plen=%u: %s",
                 type, (unsigned)flags, (unsigned)seq, (unsigned)plen, hex);
    }

    if (type == 0x03) {
        wardrive_note_sweep();
    }
}

static size_t drain_acc(uint8_t *acc, size_t len)
{
    while (len >= 2) {
        if (acc[0] != 0xA5 || acc[1] != 0x5A) {
            size_t sync = 1;
            while (sync + 1 < len && !(acc[sync] == 0xA5 && acc[sync + 1] == 0x5A)) {
                sync++;
            }
            if (sync + 1 < len) {
                memmove(acc, acc + sync, len - sync);
                len -= sync;
            } else if (acc[len - 1] == 0xA5) {
                acc[0] = 0xA5;
                return 1;
            } else {
                return 0;
            }
        }

        if (len < C6_FRAME_HDR_LEN) {
            break;
        }

        uint8_t  ver   = acc[2];
        uint8_t  type  = acc[3];
        uint16_t flags = (uint16_t)acc[4] | ((uint16_t)acc[5] << 8);
        uint16_t seq   = (uint16_t)acc[6] | ((uint16_t)acc[7] << 8);
        uint16_t plen  = (uint16_t)acc[8] | ((uint16_t)acc[9] << 8);

        if (ver != 1 || plen > C6_MAX_PLEN) {
            memmove(acc, acc + 2, len - 2);
            len -= 2;
            continue;
        }

        size_t total = C6_FRAME_HDR_LEN + (size_t)plen + C6_FRAME_TAIL_LEN;
        if (len < total) {
            break;
        }

        handle_frame(type, flags, seq, acc + C6_FRAME_HDR_LEN, plen);
        memmove(acc, acc + total, len - total);
        len -= total;
    }
    return len;
}

static void c6_sdio_rx_task(void *arg)
{
    (void)arg;
    uint8_t *rxbuf = heap_caps_aligned_calloc(64, 1, C6_RX_DMA_BYTES,
                                              MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    uint8_t *acc = malloc(C6_ACC_BYTES);
    if (!rxbuf || !acc) {
        ESP_LOGE(TAG, "OOM allocating SDIO RX buffers");
        free(rxbuf);
        free(acc);
        vTaskDelete(NULL);
        return;
    }

    size_t acc_len = 0;
    uint32_t burst = 0;
    for (;;) {
        if (s_paused) {
            burst = 0;
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        size_t got = 0;
        esp_err_t err = essl_get_packet(s_essl, rxbuf, C6_RX_DMA_BYTES, &got, 0);
        if (err == ESP_ERR_NOT_FOUND) {
            burst = 0;
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (err != ESP_OK && err != ESP_ERR_NOT_FINISHED) {
            burst = 0;
            ESP_LOGW(TAG, "essl_get_packet: %s", esp_err_to_name(err));
            vTaskDelay(pdMS_TO_TICKS(25));
            continue;
        }
        if (got == 0) {
            burst = 0;
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        size_t off = 0;
        while (off < got) {
            size_t space = C6_ACC_BYTES - acc_len;
            if (space == 0) {
                /* Unlikely unless malformed stream; drop oldest byte to resync. */
                memmove(acc, acc + 1, acc_len - 1);
                acc_len--;
                space = 1;
            }
            size_t chunk = (got - off) < space ? (got - off) : space;
            memcpy(acc + acc_len, rxbuf + off, chunk);
            acc_len += chunk;
            off += chunk;
            acc_len = drain_acc(acc, acc_len);
        }

        if (err == ESP_ERR_NOT_FINISHED && ++burst < 4) {
            continue;
        }
        burst = 0;
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

esp_err_t c6_sdio_start(void)
{
    gpio_config_t rst = {
        .pin_bit_mask = 1ULL << C6_RESET_GPIO,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&rst), TAG, "reset GPIO config failed");
    gpio_set_level(C6_RESET_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level(C6_RESET_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(1500));

    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_1;
    host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;
    host.flags |= SDMMC_HOST_FLAG_ALLOC_ALIGNED_BUF;

    sdmmc_slot_config_t slot_cfg = SDMMC_SLOT_CONFIG_DEFAULT();
    slot_cfg.width = 4;
    slot_cfg.clk = C6_SDIO_CLK_GPIO;
    slot_cfg.cmd = C6_SDIO_CMD_GPIO;
    slot_cfg.d0  = C6_SDIO_D0_GPIO;
    slot_cfg.d1  = C6_SDIO_D1_GPIO;
    slot_cfg.d2  = C6_SDIO_D2_GPIO;
    slot_cfg.d3  = C6_SDIO_D3_GPIO;

    ESP_RETURN_ON_ERROR(sdmmc_host_init(), TAG, "sdmmc_host_init failed");
    ESP_RETURN_ON_ERROR(sdmmc_host_init_slot(SDMMC_HOST_SLOT_1, &slot_cfg),
                        TAG, "sdmmc_host_init_slot failed");

    sdmmc_card_t *card = calloc(1, sizeof(sdmmc_card_t));
    if (!card) return ESP_ERR_NO_MEM;
    ESP_RETURN_ON_ERROR(sdmmc_card_init(&host, card), TAG, "sdmmc_card_init failed");

    essl_sdio_config_t cfg = {
        .card = card,
        .recv_buffer_size = 512,
    };
    ESP_RETURN_ON_ERROR(essl_sdio_init_dev(&s_essl, &cfg), TAG, "essl_sdio_init_dev failed");
    ESP_RETURN_ON_ERROR(essl_init(s_essl, 5000), TAG, "essl_init failed");

    xTaskCreatePinnedToCore(c6_sdio_rx_task, "c6_sdio", 6144, NULL, 3, NULL, 0);
    ESP_LOGI(TAG, "C6 direct SDIO up on Slot 1 @ 40 MHz (essl)");
    return ESP_OK;
}

uint32_t c6_sdio_rx_frames(void)
{
    return s_rx_frames;
}

void c6_sdio_set_paused(bool paused)
{
    s_paused = paused;
}
