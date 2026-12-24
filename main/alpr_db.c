#include "alpr_db.h"
#include "board_config.h"
#include "c6_sdio.h"
#include "display.h"
#include "gps.h"

#include <dirent.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>

#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdcard.h"

static const char *TAG = "alpr_db";

#define ALPR_MAGIC    0x52504C41U /* "ALPR" LE */
#define ALPR_VERSION  1U
#define ALPR_TMP_PATH "/sdcard/alpr_pois.tmp"
#define UPLOAD_BAUD   921600

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t rec_size;
    uint32_t count;
    uint32_t crc32;
} alpr_hdr_t;

typedef struct __attribute__((packed)) {
    int32_t  lat_e7;
    int32_t  lon_e7;
    uint16_t dir_deg;
    uint8_t  brand;
    uint8_t  flags;
} alpr_poi_t;

_Static_assert(sizeof(alpr_hdr_t) == 16, "alpr_hdr_t must be 16 bytes");
_Static_assert(sizeof(alpr_poi_t) == 12, "alpr_poi_t must be 12 bytes");

static SemaphoreHandle_t s_lock;
static alpr_poi_t       *s_pois;
static uint32_t          s_poi_count;

static uint32_t alpr_crc32(uint32_t crc, const uint8_t *buf, size_t len)
{
    uint32_t c = crc ^ 0xFFFFFFFFU;
    for (size_t i = 0; i < len; i++) {
        c ^= buf[i];
        for (int b = 0; b < 8; b++) {
            c = (c >> 1) ^ (0xEDB88320U & (uint32_t)(-(int32_t)(c & 1U)));
        }
    }
    return c ^ 0xFFFFFFFFU;
}

const char *alpr_brand_name(uint8_t brand)
{
    switch (brand) {
    case ALPR_BRAND_FLOCK:    return "FLOCK ALPR";
    case ALPR_BRAND_RAVEN:    return "RAVEN SENSOR";
    case ALPR_BRAND_MOTOROLA: return "MOTOROLA ALPR";
    case ALPR_BRAND_VIGILANT: return "VIGILANT ALPR";
    case ALPR_BRAND_AXON:     return "AXON OUTPOST";
    default:                  return "ALPR CAM";
    }
}

esp_err_t alpr_db_load(void)
{
    if (!sdcard_mounted()) return ESP_ERR_INVALID_STATE;
    if (!s_lock) s_lock = xSemaphoreCreateMutex();

    FILE *f = fopen(ALPR_DB_PATH, "rb");
    if (!f) {
        ESP_LOGI(TAG, "no %s on SD (upload with tools/fetch_and_upload_alpr.py)", ALPR_DB_PATH);
        return ESP_ERR_NOT_FOUND;
    }

    alpr_hdr_t hdr;
    if (fread(&hdr, 1, sizeof(hdr), f) != sizeof(hdr) ||
        hdr.magic != ALPR_MAGIC || hdr.version != ALPR_VERSION ||
        hdr.rec_size != sizeof(alpr_poi_t) || hdr.count == 0 || hdr.count > 2000000U) {
        fclose(f);
        ESP_LOGW(TAG, "invalid ALPR DB header");
        return ESP_ERR_INVALID_SIZE;
    }

    size_t bytes = (size_t)hdr.count * sizeof(alpr_poi_t);
    alpr_poi_t *buf = heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) {
        fclose(f);
        ESP_LOGE(TAG, "OOM allocating %lu bytes in PSRAM", (unsigned long)bytes);
        return ESP_ERR_NO_MEM;
    }

    size_t got = fread(buf, 1, bytes, f);
    fclose(f);
    if (got != bytes) {
        heap_caps_free(buf);
        ESP_LOGW(TAG, "short read on ALPR DB (%lu/%lu)", (unsigned long)got, (unsigned long)bytes);
        return ESP_ERR_INVALID_SIZE;
    }

    uint32_t crc = alpr_crc32(0, (const uint8_t *)buf, bytes);
    if (crc != hdr.crc32) {
        heap_caps_free(buf);
        ESP_LOGW(TAG, "ALPR DB CRC mismatch (got 0x%08lX exp 0x%08lX)",
                 (unsigned long)crc, (unsigned long)hdr.crc32);
        return ESP_ERR_INVALID_CRC;
    }

    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    alpr_poi_t *old = s_pois;
    s_pois = buf;
    s_poi_count = hdr.count;
    if (s_lock) xSemaphoreGive(s_lock);
    if (old) heap_caps_free(old);

    ESP_LOGI(TAG, "loaded %lu ALPR POIs (%lu KB PSRAM)",
             (unsigned long)hdr.count, (unsigned long)(bytes / 1024));
    return ESP_OK;
}

uint32_t alpr_db_count(void)
{
    uint32_t c = 0;
    if (s_lock) xSemaphoreTake(s_lock, portMAX_DELAY);
    c = s_poi_count;
    if (s_lock) xSemaphoreGive(s_lock);
    return c;
}

static void deg_to_cardinal(double deg, char out[4])
{
    static const char *dirs[8] = { "N", "NE", "E", "SE", "S", "SW", "W", "NW" };
    while (deg < 0.0)    deg += 360.0;
    while (deg >= 360.0) deg -= 360.0;
    int idx = (int)((deg + 22.5) / 45.0) & 7;
    snprintf(out, 4, "%s", dirs[idx]);
}

bool alpr_db_nearest(double lat, double lon, alpr_nearest_t *out)
{
    if (!out) return false;
    memset(out, 0, sizeof(*out));
    if (!s_lock) return false;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_pois || s_poi_count == 0) {
        xSemaphoreGive(s_lock);
        return false;
    }

    int32_t tlat = (int32_t)llround(lat * 1e7);
    int32_t tlon = (int32_t)llround(lon * 1e7);
    int32_t min_lat = tlat - 90000; /* ~1.0 km south */
    int32_t max_lat = tlat + 90000; /* ~1.0 km north */

    /* Binary search lower bound for min_lat */
    uint32_t lo = 0, hi = s_poi_count;
    while (lo < hi) {
        uint32_t mid = lo + (hi - lo) / 2U;
        if (s_pois[mid].lat_e7 < min_lat) lo = mid + 1U;
        else                              hi = mid;
    }

    double cos_lat = cos(lat * (3.14159265358979 / 180.0));
    double best_d2 = 1000.0 * 1000.0;
    const alpr_poi_t *best = NULL;
    double best_dx = 0.0, best_dy = 0.0;

    for (uint32_t i = lo; i < s_poi_count && s_pois[i].lat_e7 <= max_lat; i++) {
        const alpr_poi_t *p = &s_pois[i];
        double dy = (double)(p->lat_e7 - tlat) * 0.01113195;
        double dx = (double)(p->lon_e7 - tlon) * 0.01113195 * cos_lat;
        double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
            best_d2 = d2;
            best = p;
            best_dx = dx;
            best_dy = dy;
        }
    }

    if (best) {
        out->valid   = true;
        out->poi_idx = (uint32_t)(best - s_pois);
        out->dist_m  = (uint32_t)sqrt(best_d2);
        out->dir_deg = best->dir_deg;
        out->brand   = best->brand;
        double brg = atan2(best_dx, best_dy) * (180.0 / 3.14159265358979);
        deg_to_cardinal(brg, out->cardinal);
    }

    xSemaphoreGive(s_lock);
    return out->valid;
}

static void u0_send(const char *s)
{
    uart_write_bytes(UART_NUM_0, s, strlen(s));
    uart_wait_tx_done(UART_NUM_0, pdMS_TO_TICKS(100));
}

static bool u0_read_exact(uint8_t *dst, size_t n, uint32_t timeout_ms)
{
    size_t got = 0;
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    while (got < n) {
        int64_t rem_ms = (deadline - esp_timer_get_time()) / 1000LL;
        if (rem_ms <= 0) return false;
        int r = uart_read_bytes(UART_NUM_0, dst + got, n - got,
                                pdMS_TO_TICKS(rem_ms > 100 ? 100 : (uint32_t)rem_ms));
        if (r > 0) got += (size_t)r;
    }
    return true;
}

static void handle_sdput(uint32_t total_bytes, uint32_t expected_crc)
{
    if (!sdcard_mounted() || total_bytes < sizeof(alpr_hdr_t) || total_bytes > 32U * 1024U * 1024U) {
        u0_send("\nSDPUT_ERR,BAD_ARGS\n");
        return;
    }

    uint8_t *chunk = heap_caps_malloc(4096, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!chunk) chunk = malloc(4096);
    if (!chunk) {
        u0_send("\nSDPUT_ERR,OOM\n");
        return;
    }

    c6_sdio_set_paused(true);
    FILE *f = fopen(ALPR_TMP_PATH, "wb");
    if (!f) {
        c6_sdio_set_paused(false);
        free(chunk);
        u0_send("\nSDPUT_ERR,OPEN\n");
        return;
    }

    uint8_t *fbuf = heap_caps_malloc(32768, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (fbuf) setvbuf(f, (char *)fbuf, _IOFBF, 32768);

    esp_log_level_set("*", ESP_LOG_NONE);
    u0_send("\nSDPUT_READY,921600\n");
    vTaskDelay(pdMS_TO_TICKS(60));
    uart_set_baudrate(UART_NUM_0, UPLOAD_BAUD);
    uart_flush_input(UART_NUM_0);

    uint32_t written = 0;
    uint32_t full_crc = 0;
    bool ok = true;

    while (written < total_bytes) {
        uint8_t sync[2] = {0};
        if (!u0_read_exact(&sync[0], 1, 5000)) { ok = false; break; }
        if (sync[0] != 0x5AU) continue;
        if (!u0_read_exact(&sync[1], 1, 1000)) { ok = false; break; }
        if (sync[1] != 0xA5U) continue;

        uint8_t len_le[2];
        if (!u0_read_exact(len_le, 2, 1000)) { ok = false; break; }
        uint16_t clen = (uint16_t)len_le[0] | ((uint16_t)len_le[1] << 8);
        if (clen == 0 || clen > 4096U || written + clen > total_bytes) {
            uart_flush_input(UART_NUM_0);
            u0_send("R\n");
            continue;
        }

        if (!u0_read_exact(chunk, clen, 2000)) {
            uart_flush_input(UART_NUM_0);
            u0_send("R\n");
            continue;
        }

        uint8_t crc_le[4];
        if (!u0_read_exact(crc_le, 4, 1000)) {
            uart_flush_input(UART_NUM_0);
            u0_send("R\n");
            continue;
        }
        uint32_t rx_crc = (uint32_t)crc_le[0] | ((uint32_t)crc_le[1] << 8) |
                          ((uint32_t)crc_le[2] << 16) | ((uint32_t)crc_le[3] << 24);
        if (alpr_crc32(0, chunk, clen) != rx_crc) {
            uart_flush_input(UART_NUM_0);
            u0_send("R\n");
            continue;
        }

        if (fwrite(chunk, 1, clen, f) != clen) {
            ok = false;
            break;
        }
        full_crc = alpr_crc32(full_crc, chunk, clen);
        written += clen;
        u0_send("K\n");
    }

    if (fflush(f) != 0) ok = false;
    fclose(f);
    free(fbuf);
    free(chunk);

    if (ok && written == total_bytes && full_crc == expected_crc) {
        remove(ALPR_DB_PATH);
        if (rename(ALPR_TMP_PATH, ALPR_DB_PATH) == 0 && alpr_db_load() == ESP_OK) {
            char done[48];
            snprintf(done, sizeof(done), "SDPUT_OK,%lu\n", (unsigned long)alpr_db_count());
            u0_send(done);
        } else {
            u0_send("SDPUT_ERR,LOAD\n");
        }
    } else {
        remove(ALPR_TMP_PATH);
        u0_send("SDPUT_ERR,CRC\n");
    }

    vTaskDelay(pdMS_TO_TICKS(80));
    uart_set_baudrate(UART_NUM_0, 115200);
    esp_log_level_set("*", ESP_LOG_INFO);
    c6_sdio_set_paused(false);
}

static void handle_sdls(void)
{
    if (!sdcard_mounted()) {
        u0_send("\nSDLS_ERR,NO_SD\n");
        return;
    }

    c6_sdio_set_paused(true);
    esp_log_level_set("*", ESP_LOG_NONE);
    vTaskDelay(pdMS_TO_TICKS(30));

    u0_send("\nSDLS_BEGIN\n");
    DIR *dir = opendir(SD_MOUNT_POINT);
    if (dir) {
        struct dirent *ent;
        char path[320];
        char line[360];
        while ((ent = readdir(dir)) != NULL) {
            if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) {
                continue;
            }
            snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, ent->d_name);
            struct stat st;
            unsigned long sz = 0;
            if (stat(path, &st) == 0) {
                sz = (unsigned long)st.st_size;
            }
            snprintf(line, sizeof(line), "F,%s,%lu\n", ent->d_name, sz);
            u0_send(line);
        }
        closedir(dir);
    }
    u0_send("SDLS_END\n");

    vTaskDelay(pdMS_TO_TICKS(30));
    esp_log_level_set("*", ESP_LOG_INFO);
    c6_sdio_set_paused(false);
}

static bool u0_read_ack(char *out_ch, uint32_t timeout_ms)
{
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    while (esp_timer_get_time() < deadline) {
        uint8_t b = 0;
        int64_t rem_ms = (deadline - esp_timer_get_time()) / 1000LL;
        if (rem_ms <= 0) break;
        int r = uart_read_bytes(UART_NUM_0, &b, 1,
                                pdMS_TO_TICKS(rem_ms > 50 ? 50 : (uint32_t)rem_ms));
        if (r > 0) {
            if (b == 'K' || b == 'R') {
                *out_ch = (char)b;
                return true;
            }
        }
    }
    return false;
}

static void handle_sdget(const char *fname)
{
    if (!sdcard_mounted() || !fname || !fname[0] ||
        strchr(fname, '/') != NULL || strchr(fname, '\\') != NULL ||
        strstr(fname, "..") != NULL) {
        u0_send("\nSDGET_ERR,BAD_ARGS\n");
        return;
    }

    char path[128];
    snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, fname);

    FILE *f = fopen(path, "rb");
    if (!f) {
        u0_send("\nSDGET_ERR,OPEN\n");
        return;
    }

    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        u0_send("\nSDGET_ERR,SIZE\n");
        return;
    }
    long fsz = ftell(f);
    if (fsz < 0) {
        fclose(f);
        u0_send("\nSDGET_ERR,SIZE\n");
        return;
    }
    fseek(f, 0, SEEK_SET);
    uint32_t total_bytes = (uint32_t)fsz;

    uint8_t *chunk = heap_caps_malloc(4096, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!chunk) chunk = malloc(4096);
    if (!chunk) {
        fclose(f);
        u0_send("\nSDGET_ERR,OOM\n");
        return;
    }

    c6_sdio_set_paused(true);
    esp_log_level_set("*", ESP_LOG_NONE);

    if (total_bytes == 0) {
        fclose(f);
        free(chunk);
        u0_send("\nSDGET_READY,0,115200\nSDGET_OK,00000000\n");
        vTaskDelay(pdMS_TO_TICKS(30));
        esp_log_level_set("*", ESP_LOG_INFO);
        c6_sdio_set_paused(false);
        return;
    }

    char rdy[64];
    snprintf(rdy, sizeof(rdy), "\nSDGET_READY,%lu,921600\n", (unsigned long)total_bytes);
    u0_send(rdy);
    vTaskDelay(pdMS_TO_TICKS(60));
    uart_set_baudrate(UART_NUM_0, UPLOAD_BAUD);
    uart_flush_input(UART_NUM_0);

    uint32_t sent = 0;
    uint32_t full_crc = 0;
    bool ok = true;

    while (sent < total_bytes) {
        size_t want = (total_bytes - sent) < 4096U ? (size_t)(total_bytes - sent) : 4096U;
        size_t got = fread(chunk, 1, want, f);
        if (got == 0) {
            ok = false;
            break;
        }
        uint32_t ccrc = alpr_crc32(0, chunk, got);
        uint8_t hdr[4] = {
            0x5AU, 0xA5U,
            (uint8_t)(got & 0xFFU),
            (uint8_t)((got >> 8) & 0xFFU),
        };
        uint8_t trl[4] = {
            (uint8_t)(ccrc & 0xFFU),
            (uint8_t)((ccrc >> 8) & 0xFFU),
            (uint8_t)((ccrc >> 16) & 0xFFU),
            (uint8_t)((ccrc >> 24) & 0xFFU),
        };

        bool ack_ok = false;
        for (int attempt = 0; attempt < 6; attempt++) {
            uart_write_bytes(UART_NUM_0, (const char *)hdr, sizeof(hdr));
            uart_write_bytes(UART_NUM_0, (const char *)chunk, got);
            uart_write_bytes(UART_NUM_0, (const char *)trl, sizeof(trl));
            uart_wait_tx_done(UART_NUM_0, pdMS_TO_TICKS(1000));

            char ack = 0;
            if (!u0_read_ack(&ack, 3000)) {
                continue;
            }
            if (ack == 'K') {
                ack_ok = true;
                break;
            }
        }
        if (!ack_ok) {
            ok = false;
            break;
        }
        full_crc = alpr_crc32(full_crc, chunk, got);
        sent += (uint32_t)got;
    }

    fclose(f);
    free(chunk);

    if (ok && sent == total_bytes) {
        char done[48];
        snprintf(done, sizeof(done), "SDGET_OK,%08lX\n", (unsigned long)full_crc);
        u0_send(done);
    } else {
        u0_send("SDGET_ERR,ABORT\n");
    }

    vTaskDelay(pdMS_TO_TICKS(80));
    uart_set_baudrate(UART_NUM_0, 115200);
    esp_log_level_set("*", ESP_LOG_INFO);
    c6_sdio_set_paused(false);
}

static void console_loader_task(void *arg)
{
    (void)arg;
    char   line[80];
    size_t li = 0;
    uint8_t b;

    for (;;) {
        int r = uart_read_bytes(UART_NUM_0, &b, 1, pdMS_TO_TICKS(100));
        if (r <= 0) continue;
        if (b == '\r' || b == '\n') {
            if (li == 0) continue;
            line[li] = '\0';
            li = 0;

            if (strcmp(line, "SDSTAT") == 0) {
                char msg[48];
                snprintf(msg, sizeof(msg), "\nSDSTAT,POIS=%lu,SD=%d\n",
                         (unsigned long)alpr_db_count(), sdcard_mounted() ? 1 : 0);
                u0_send(msg);
            } else if (strcmp(line, "GPSSTAT") == 0) {
                gps_diag_t d;
                gps_get_diag(&d);
                char msg[192];
                snprintf(msg, sizeof(msg),
                         "\nGPSSTAT,online=%d,fix=%d,pin=%d,baud=%d,rx=%lu,gga=%lu,rmc=%lu,gsv=%lu,txt=%lu,bad=%lu,qual=%u,sats=%u,view=%u,sig=%u,snr=%u,ant=%s\n",
                         d.online ? 1 : 0, d.has_fix ? 1 : 0, d.rx_pin, d.baud,
                         (unsigned long)d.rx_bytes, (unsigned long)d.gga_cnt,
                         (unsigned long)d.rmc_cnt, (unsigned long)d.gsv_cnt,
                         (unsigned long)d.txt_cnt, (unsigned long)d.bad_cksum,
                         (unsigned)d.fix_qual, (unsigned)d.sats_tracked,
                         (unsigned)d.sats_in_view, (unsigned)d.sats_with_snr,
                         (unsigned)d.max_snr, d.antenna[0] ? d.antenna : "--");
                u0_send(msg);
            } else if (strcmp(line, "GPSDUMP") == 0) {
                static char raw[16][GPS_RAW_LINE_MAX];
                gps_diag_t d;
                gps_get_diag(&d);
                esp_log_level_set("*", ESP_LOG_NONE);
                vTaskDelay(pdMS_TO_TICKS(30));
                u0_send("\nGPSDUMP_BEGIN\n");
                char hdr[192];
                snprintf(hdr, sizeof(hdr),
                         "GPSSTAT,online=%d,fix=%d,pin=%d,baud=%d,rx=%lu,gga=%lu,rmc=%lu,gsv=%lu,txt=%lu,bad=%lu,qual=%u,sats=%u,view=%u,sig=%u,snr=%u,ant=%s\n",
                         d.online ? 1 : 0, d.has_fix ? 1 : 0, d.rx_pin, d.baud,
                         (unsigned long)d.rx_bytes, (unsigned long)d.gga_cnt,
                         (unsigned long)d.rmc_cnt, (unsigned long)d.gsv_cnt,
                         (unsigned long)d.txt_cnt, (unsigned long)d.bad_cksum,
                         (unsigned)d.fix_qual, (unsigned)d.sats_tracked,
                         (unsigned)d.sats_in_view, (unsigned)d.sats_with_snr,
                         (unsigned)d.max_snr, d.antenna[0] ? d.antenna : "--");
                u0_send(hdr);
                size_t cnt = gps_copy_raw_lines(raw, 16);
                char out_line[GPS_RAW_LINE_MAX + 8];
                for (size_t i = 0; i < cnt; i++) {
                    snprintf(out_line, sizeof(out_line), "N,%s\n", raw[i]);
                    u0_send(out_line);
                }
                u0_send("GPSDUMP_END\n");
                vTaskDelay(pdMS_TO_TICKS(30));
                esp_log_level_set("*", ESP_LOG_INFO);
            } else if (strcmp(line, "SDLS") == 0) {
                handle_sdls();
            } else if (strcmp(line, "SDSNAP") == 0) {
                c6_sdio_set_paused(true);
                esp_log_level_set("*", ESP_LOG_NONE);
                vTaskDelay(pdMS_TO_TICKS(30));
                esp_err_t serr = display_save_screenshot("/sdcard/snap-live.bmp");
                vTaskDelay(pdMS_TO_TICKS(30));
                esp_log_level_set("*", ESP_LOG_INFO);
                c6_sdio_set_paused(false);
                u0_send(serr == ESP_OK ? "\nSDSNAP_OK,snap-live.bmp\n" : "\nSDSNAP_ERR\n");
            } else if (strncmp(line, "SDTAB,", 6) == 0) {
                int idx = atoi(line + 6);
                display_request_tab(idx);
                char msg[32];
                snprintf(msg, sizeof(msg), "\nSDTAB_OK,%d\n", idx);
                u0_send(msg);
            } else if (strncmp(line, "SDGET,", 6) == 0) {
                handle_sdget(line + 6);
            } else if (strncmp(line, "SDPUT,", 6) == 0) {
                char *c1 = strchr(line + 6, ',');
                if (c1) {
                    *c1 = '\0';
                    uint32_t sz  = (uint32_t)strtoul(line + 6, NULL, 10);
                    uint32_t crc = (uint32_t)strtoul(c1 + 1, NULL, 16);
                    handle_sdput(sz, crc);
                }
            }
        } else if (li + 1 < sizeof(line)) {
            line[li++] = (char)b;
        } else {
            li = 0;
        }
    }
}

void alpr_db_start_console_loader(void)
{
    if (!uart_is_driver_installed(UART_NUM_0)) {
        ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 16384, 0, 0, NULL, 0));
    }
    xTaskCreatePinnedToCore(console_loader_task, "alpr_loader", 6144, NULL, 5, NULL, 0);
    ESP_LOGI(TAG, "console loader ready on UART0");
}
