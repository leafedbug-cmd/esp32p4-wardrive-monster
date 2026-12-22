#include "c6_sdio.h"

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "board_config.h"
#include "driver/gpio.h"
#include "driver/sdmmc_host.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_serial_slave_link/essl_sdio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "node_fleet.h"
#include "node_proto.h"
#include "sdcard.h"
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
#define C6_FRAME_HDR_LEN   C6_HDR_LEN
#define C6_FRAME_TAIL_LEN  C6_CRC_LEN
#define C6_MAX_PLEN        C6_MAX_PAYLOAD

#define C6_OTA_IMG_PATH    SD_MOUNT_POINT "/c6_hub.bin"
#define C6_OTA_FLAG_PATH   SD_MOUNT_POINT "/c6_update.flag"

static essl_handle_t     s_essl;
static volatile uint32_t s_rx_frames;
static volatile int64_t  s_last_seen_us;
static volatile bool     s_paused;
static uint8_t           s_type_logs[256];
static uint8_t           s_last_ch;
static uint32_t          s_wifi_since_sweep;
static uint16_t          s_tx_seq;

static SemaphoreHandle_t s_ota_ack_sem;
static c6_ota_ack_t      s_ota_ack;
static volatile bool     s_ota_in_flight;

static void handle_frame(uint8_t type, uint8_t src, uint8_t flags, uint16_t seq,
                         const uint8_t *payload, uint16_t plen)
{
    (void)src;
    s_rx_frames++;
    s_last_seen_us = esp_timer_get_time();

    /* New dedicated C6 ESP-NOW hub frames */
    if (type == C6_MSG_HUB_HB) {
        c6_hub_hb_t hb;
        if (c6_decode_hub_hb(payload, plen, &hb)) {
            node_fleet_on_hub_hb(&hb);
        }
        return;
    }

    if (type == C6_MSG_NODE_OBS) {
        c6_node_obs_t obs;
        if (c6_decode_node_obs(payload, plen, &obs)) {
            node_fleet_on_node_obs(obs.node_id, obs.link_rssi, obs.kind);
            if (obs.kind == WN_OBS_WIFI) {
                wardrive_log_wifi_src(obs.node_id, obs.addr, obs.name,
                                      obs.auth, obs.channel, obs.obs_rssi);
            } else if (obs.kind == WN_OBS_BLE) {
                wardrive_log_ble_src(obs.node_id, obs.addr, obs.name,
                                     obs.obs_rssi, false);
            }
        }
        return;
    }

    if (type == C6_MSG_NODE_HB) {
        c6_node_hb_t nhb;
        if (c6_decode_node_hb(payload, plen, &nhb)) {
            if (node_fleet_on_node_hb(&nhb)) {
                wardrive_note_sweep();
            }
        }
        return;
    }

    if (type == C6_MSG_OTA_ACK) {
        c6_ota_ack_t ack;
        if (c6_decode_ota_ack(payload, plen, &ack)) {
            s_ota_ack = ack;
            if (s_ota_ack_sem) xSemaphoreGive(s_ota_ack_sem);
        }
        return;
    }

    /* Legacy onboard C6 scanner frames (before one-time c6_hub pad flash) */
    if (type == C6_MSG_LEGACY_AP && plen >= 13) {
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
        ESP_LOGI(TAG, "C6 frame type=0x%02x flags=0x%02x seq=%u plen=%u: %s",
                 type, (unsigned)flags, (unsigned)seq, (unsigned)plen, hex);
    }

    if (type == C6_MSG_LEGACY_HB) {
        wardrive_note_sweep();
    }
}

static size_t drain_acc(uint8_t *acc, size_t len)
{
    while (len >= 2) {
        if (acc[0] != C6_MAGIC0 || acc[1] != C6_MAGIC1) {
            size_t sync = 1;
            while (sync + 1 < len && !(acc[sync] == C6_MAGIC0 && acc[sync + 1] == C6_MAGIC1)) {
                sync++;
            }
            if (sync + 1 < len) {
                memmove(acc, acc + sync, len - sync);
                len -= sync;
            } else if (acc[len - 1] == C6_MAGIC0) {
                acc[0] = C6_MAGIC0;
                return 1;
            } else {
                return 0;
            }
        }

        if (len < C6_FRAME_HDR_LEN) break;

        uint8_t  ver   = acc[2];
        uint8_t  type  = acc[3];
        uint8_t  src   = acc[4];
        uint8_t  flags = acc[5];
        uint16_t seq   = wn_get_u16(acc + 6);
        uint16_t plen  = wn_get_u16(acc + 8);

        if (ver != C6_PROTO_VER || plen > C6_MAX_PLEN) {
            memmove(acc, acc + 2, len - 2);
            len -= 2;
            continue;
        }

        size_t total = C6_FRAME_HDR_LEN + (size_t)plen + C6_FRAME_TAIL_LEN;
        if (len < total) break;

        uint32_t want = wn_get_u32(acc + C6_FRAME_HDR_LEN + plen);
        uint32_t got  = wn_crc32(acc, C6_FRAME_HDR_LEN + plen);
        if (want != got) {
            memmove(acc, acc + 2, len - 2);
            len -= 2;
            continue;
        }

        handle_frame(type, src, flags, seq, acc + C6_FRAME_HDR_LEN, plen);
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
            vTaskDelay(pdMS_TO_TICKS(s_ota_in_flight ? 2 : 10));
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
            vTaskDelay(pdMS_TO_TICKS(s_ota_in_flight ? 2 : 10));
            continue;
        }

        size_t off = 0;
        while (off < got) {
            size_t space = C6_ACC_BYTES - acc_len;
            if (space == 0) {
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

static esp_err_t ota_send_cmd_wait(uint8_t cmd, const void *payload, uint16_t plen,
                                   uint32_t timeout_ms, uint8_t *tx_dma)
{
    size_t n = c6_frame_encode(tx_dma, 512, cmd, 0, 0, ++s_tx_seq, payload, plen);
    if (n == 0) return ESP_ERR_INVALID_SIZE;
    (void)xSemaphoreTake(s_ota_ack_sem, 0);
    esp_err_t err = essl_send_packet(s_essl, tx_dma, n, 200);
    if (err != ESP_OK) return err;
    if (xSemaphoreTake(s_ota_ack_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    if (s_ota_ack.cmd != cmd || s_ota_ack.status != 0) {
        ESP_LOGE(TAG, "OTA cmd=0x%02x NACK status=%d off=%lu",
                 cmd, (int)s_ota_ack.status, (unsigned long)s_ota_ack.offset);
        return ESP_FAIL;
    }
    return ESP_OK;
}

esp_err_t c6_sdio_try_sd_ota(void)
{
    if (!s_essl || !sdcard_mounted()) return ESP_ERR_NOT_FOUND;

    struct stat st_flag, st_img;
    if (stat(C6_OTA_FLAG_PATH, &st_flag) != 0) return ESP_ERR_NOT_FOUND;
    if (stat(C6_OTA_IMG_PATH, &st_img) != 0 || st_img.st_size <= 0) {
        ESP_LOGW(TAG, "c6_update.flag present but %s missing/empty", C6_OTA_IMG_PATH);
        return ESP_ERR_NOT_FOUND;
    }

    node_hub_status_t hub;
    node_fleet_get_hub(&hub);
    if (!hub.hub_mode) {
        ESP_LOGW(TAG, "C6 is not running c6_hub yet; perform one-time wired pad flash first");
        return ESP_ERR_NOT_SUPPORTED;
    }

    FILE *f = fopen(C6_OTA_IMG_PATH, "rb");
    if (!f) return ESP_FAIL;

    uint8_t *tx_dma = heap_caps_aligned_calloc(64, 1, 512, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    uint8_t *chunk_pl = malloc(4 + C6_OTA_CHUNK_MAX);
    if (!tx_dma || !chunk_pl) {
        fclose(f);
        free(tx_dma);
        free(chunk_pl);
        return ESP_ERR_NO_MEM;
    }

    uint32_t total = (uint32_t)st_img.st_size;
    ESP_LOGI(TAG, "Starting C6 SDIO OTA from %s (%lu bytes)...", C6_OTA_IMG_PATH, (unsigned long)total);
    s_ota_in_flight = true;

    uint8_t begin_pl[C6_OTA_BEGIN_PLEN];
    wn_put_u32(begin_pl, total);
    esp_err_t err = ota_send_cmd_wait(C6_CMD_OTA_BEGIN, begin_pl, sizeof(begin_pl), 10000, tx_dma);
    if (err != ESP_OK) goto out;

    uint32_t off = 0;
    uint32_t crc_state = 0xFFFFFFFFU;
    while (off < total) {
        size_t want = (total - off) < C6_OTA_CHUNK_MAX ? (total - off) : C6_OTA_CHUNK_MAX;
        size_t got = fread(chunk_pl + 4, 1, want, f);
        if (got != want) { err = ESP_FAIL; goto out; }
        wn_put_u32(chunk_pl, off);
        err = ota_send_cmd_wait(C6_CMD_OTA_CHUNK, chunk_pl, (uint16_t)(4 + got), 5000, tx_dma);
        if (err != ESP_OK) goto out;
        crc_state = wn_crc32_update(crc_state, chunk_pl + 4, got);
        off += (uint32_t)got;
        if ((off % 65536U) < C6_OTA_CHUNK_MAX || off == total) {
            ESP_LOGI(TAG, "C6 OTA: %lu / %lu bytes", (unsigned long)off, (unsigned long)total);
        }
    }

    uint8_t end_pl[C6_OTA_END_PLEN];
    wn_put_u32(end_pl + 0, total);
    wn_put_u32(end_pl + 4, ~crc_state);
    err = ota_send_cmd_wait(C6_CMD_OTA_END, end_pl, sizeof(end_pl), 10000, tx_dma);
    if (err == ESP_OK) {
        unlink(C6_OTA_FLAG_PATH);
        ESP_LOGI(TAG, "C6 SDIO OTA COMPLETE; removed %s", C6_OTA_FLAG_PATH);
    }

out:
    s_ota_in_flight = false;
    fclose(f);
    free(tx_dma);
    free(chunk_pl);
    return err;
}

esp_err_t c6_sdio_start(void)
{
    if (!s_ota_ack_sem) {
        s_ota_ack_sem = xSemaphoreCreateBinary();
    }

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

bool c6_sdio_online(void)
{
    int64_t last = s_last_seen_us;
    if (last == 0) return false;
    return (esp_timer_get_time() - last) < 15000000LL;
}

uint32_t c6_sdio_rx_frames(void)
{
    return s_rx_frames;
}

void c6_sdio_set_paused(bool paused)
{
    s_paused = paused;
}
