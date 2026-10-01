#include "wardrive.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

#include "board_config.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi_types.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "wardrive";

#define SEEN_MAX   8192          /* 56 KiB of dedupe keys, parked in PSRAM     */
#define ROW_MAX    320           /* 32-octet SSID escaped + every other field  */

/* A dedupe key: the 6-byte address plus a type tag so a Wi-Fi BSSID and a BLE
 * address that happen to collide are still counted separately. */
typedef struct __attribute__((packed)) {
    uint8_t addr[6];
    uint8_t type;                /* 0 = Wi-Fi, 1 = BLE */
} seen_key_t;

static SemaphoreHandle_t s_lock;
static FILE             *s_file;
static seen_key_t       *s_seen;
static size_t            s_seen_count;
static int64_t           s_start_us;
static wardrive_stats_t  s_stats;

/* Current GPS fix. Guarded by s_lock, so write_row() (under the lock) reads it
 * directly. Zeroed until the GPS task reports a fix. */
static double s_lat, s_lon, s_alt, s_hdop;
static bool   s_have_fix;

/* Live feed state, all under s_lock. */
static wardrive_dev_t s_feed[WARDRIVE_FEED_MAX];
static size_t         s_feed_count;   /* valid entries, newest at index 0 */
static uint32_t       s_seq;
static bool           s_hit;
static uint8_t        s_act[WARDRIVE_ACT_MAX];
static size_t         s_act_count;
static uint8_t        s_sweep_new;    /* new finds in the sweep in progress */
static uint16_t       s_rssi_bins[WARDRIVE_RSSI_BINS];

/* Newest-first insert; the oldest entry falls off the end. */
static void feed_push(const wardrive_dev_t *d)
{
    size_t keep = s_feed_count < WARDRIVE_FEED_MAX ? s_feed_count
                                                   : WARDRIVE_FEED_MAX - 1;
    memmove(&s_feed[1], &s_feed[0], keep * sizeof(s_feed[0]));
    s_feed[0] = *d;
    if (s_feed_count < WARDRIVE_FEED_MAX) s_feed_count++;
}

static void act_push(uint8_t n)
{
    if (s_act_count < WARDRIVE_ACT_MAX) {
        s_act[s_act_count++] = n;
    } else {
        memmove(&s_act[0], &s_act[1], (WARDRIVE_ACT_MAX - 1) * sizeof(s_act[0]));
        s_act[WARDRIVE_ACT_MAX - 1] = n;
    }
}

static void rssi_bin(int8_t rssi)
{
    int idx;
    if      (rssi >= -40) idx = 0;
    else if (rssi >= -50) idx = 1;
    else if (rssi >= -60) idx = 2;
    else if (rssi >= -70) idx = 3;
    else if (rssi >= -80) idx = 4;
    else                  idx = 5;
    if (s_rssi_bins[idx] < 0xFFFF) s_rssi_bins[idx]++;
}

static bool lock(void)   { return s_lock && xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE; }
static void unlock(void) { if (s_lock) xSemaphoreGive(s_lock); }

/* Linear-probe membership test + insert. Returns true if the key was new. */
static bool mark_seen(const uint8_t addr[6], uint8_t type)
{
    if (s_seen_count >= SEEN_MAX) return false;   /* table full: treat as repeat */
    for (size_t i = 0; i < s_seen_count; i++) {
        if (s_seen[i].type == type && memcmp(s_seen[i].addr, addr, 6) == 0) {
            return false;
        }
    }
    memcpy(s_seen[s_seen_count].addr, addr, 6);
    s_seen[s_seen_count].type = type;
    s_seen_count++;
    return true;
}

/* WiGLE keys off the first bracketed capability token; we only have the
 * summarised authmode, so emit the closest canonical spelling. */
static const char *auth_field(uint8_t authmode)
{
    switch ((wifi_auth_mode_t)authmode) {
    case WIFI_AUTH_OPEN:          return "[ESS]";
    case WIFI_AUTH_WEP:           return "[WEP][ESS]";
    case WIFI_AUTH_WPA_PSK:       return "[WPA-PSK-CCMP+TKIP][ESS]";
    case WIFI_AUTH_WPA2_PSK:      return "[WPA2-PSK-CCMP][ESS]";
    case WIFI_AUTH_WPA_WPA2_PSK:  return "[WPA-PSK-CCMP+TKIP][WPA2-PSK-CCMP][ESS]";
    case WIFI_AUTH_WPA3_PSK:      return "[WPA3-SAE-CCMP][ESS]";
    case WIFI_AUTH_WPA2_WPA3_PSK: return "[WPA2-PSK-CCMP][WPA3-SAE-CCMP][ESS]";
    case WIFI_AUTH_OWE:           return "[WPA3-OWE-CCMP][ESS]";
    default:                      return "[ESS]";
    }
}

/* Escape a quote/comma/newline-bearing SSID or name for a CSV field. */
static void csv_escape(const char *in, char *out, size_t out_sz)
{
    size_t o = 0;
    if (out_sz == 0) return;
    out[o++] = '"';
    for (const char *p = in; p && *p && o + 2 < out_sz; p++) {
        if (*p == '"') { if (o + 3 >= out_sz) break; out[o++] = '"'; out[o++] = '"'; }
        else if (*p == '\n' || *p == '\r') { out[o++] = ' '; }
        else { out[o++] = *p; }
    }
    if (o + 1 < out_sz) out[o++] = '"';
    out[o] = '\0';
}

static void mac_str(const uint8_t a[6], char *out)
{
    snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
             a[0], a[1], a[2], a[3], a[4], a[5]);
}

/* WiGLE "FirstSeen" wants a timestamp. With no RTC we emit a synthetic epoch
 * offset from boot so rows stay ordered and parseable; a GPS/RTC fix later can
 * replace this cleanly. */
static void stamp(char *out, size_t sz)
{
    uint32_t s = (uint32_t)((esp_timer_get_time() - s_start_us) / 1000000);
    snprintf(out, sz, "2000-01-01 %02lu:%02lu:%02lu",
             (unsigned long)((s / 3600) % 24),
             (unsigned long)((s / 60) % 60),
             (unsigned long)(s % 60));
}

esp_err_t wardrive_start(void)
{
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) return ESP_ERR_NO_MEM;
    }
    if (!s_seen) {
        s_seen = heap_caps_malloc(sizeof(seen_key_t) * SEEN_MAX, MALLOC_CAP_SPIRAM);
        if (!s_seen) s_seen = heap_caps_malloc(sizeof(seen_key_t) * SEEN_MAX, MALLOC_CAP_8BIT);
        if (!s_seen) return ESP_ERR_NO_MEM;
    }
    if (!lock()) return ESP_FAIL;
    if (s_stats.running) { unlock(); return ESP_OK; }

    char path[96];
    /* No RTC, so number files by boot session rather than wall-clock date. */
    snprintf(s_stats.file, sizeof(s_stats.file), "wardrive-%08lx.csv",
             (unsigned long)(esp_timer_get_time() / 1000000));
    snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, s_stats.file);

    s_file = fopen(path, "w");
    if (!s_file) {
        ESP_LOGE(TAG, "cannot open %s", path);
        s_stats.sd_error = true;
        unlock();
        return ESP_ERR_INVALID_STATE;
    }
    /* WiGLE pre-header + CSV column header. */
    fprintf(s_file,
        "WigleWifi-1.4,appRelease=wardrive-monster,model=ESP32-P4,"
        "release=1.0,device=waveshare-p4-wifi6,display=ST7796S,board=esp32p4,brand=waveshare\n");
    fprintf(s_file,
        "MAC,SSID,AuthMode,FirstSeen,Channel,RSSI,CurrentLatitude,CurrentLongitude,"
        "AltitudeMeters,AccuracyMeters,Type\n");
    fflush(s_file);

    s_seen_count = 0;
    s_feed_count = 0;
    s_act_count  = 0;
    s_sweep_new  = 0;
    s_seq        = 0;
    s_hit        = false;
    memset(s_rssi_bins, 0, sizeof(s_rssi_bins));
    s_start_us   = esp_timer_get_time();
    memset(&s_stats.wifi_unique, 0, sizeof(wardrive_stats_t) - offsetof(wardrive_stats_t, wifi_unique));
    s_stats.running  = true;
    s_stats.sd_error = false;
    unlock();
    ESP_LOGI(TAG, "logging to %s", path);
    return ESP_OK;
}

esp_err_t wardrive_stop(void)
{
    if (!lock()) return ESP_FAIL;
    if (s_file) { fflush(s_file); fclose(s_file); s_file = NULL; }
    s_stats.running = false;
    unlock();
    return ESP_OK;
}

bool wardrive_running(void)
{
    bool r = false;
    if (lock()) { r = s_stats.running; unlock(); }
    return r;
}

wardrive_stats_t wardrive_get_stats(void)
{
    wardrive_stats_t out = {0};
    if (lock()) {
        out = s_stats;
        if (s_stats.running) out.elapsed_s = (uint32_t)((esp_timer_get_time() - s_start_us) / 1000000);
        unlock();
    }
    return out;
}

void wardrive_note_sweep(void)
{
    if (lock()) {
        s_stats.wifi_sweeps++;
        act_push(s_sweep_new);
        s_sweep_new = 0;
        unlock();
    }
}

size_t wardrive_recent(wardrive_dev_t *out, size_t max)
{
    size_t n = 0;
    if (lock()) {
        n = s_feed_count < max ? s_feed_count : max;
        memcpy(out, s_feed, n * sizeof(out[0]));
        unlock();
    }
    return n;
}

uint32_t wardrive_seq(void)
{
    uint32_t v = 0;
    if (lock()) { v = s_seq; unlock(); }
    return v;
}

bool wardrive_take_hit(void)
{
    bool v = false;
    if (lock()) { v = s_hit; s_hit = false; unlock(); }
    return v;
}

size_t wardrive_activity(uint8_t *out, size_t max)
{
    size_t n = 0;
    if (lock()) {
        n = s_act_count < max ? s_act_count : max;
        /* Return the newest `n` samples, still oldest-first. */
        memcpy(out, &s_act[s_act_count - n], n * sizeof(out[0]));
        unlock();
    }
    return n;
}

void wardrive_rssi_hist(uint16_t out[WARDRIVE_RSSI_BINS])
{
    if (lock()) {
        memcpy(out, s_rssi_bins, sizeof(s_rssi_bins));
        unlock();
    }
}

void wardrive_set_position(double lat, double lon, double alt_m,
                           double hdop_m, bool valid)
{
    if (!lock()) return;
    s_lat = lat; s_lon = lon; s_alt = alt_m; s_hdop = hdop_m;
    s_have_fix = valid;
    unlock();
}

bool wardrive_has_fix(void)
{
    bool r = false;
    if (lock()) { r = s_have_fix; unlock(); }
    return r;
}

static esp_err_t write_row(const uint8_t addr[6], const char *name, const char *auth,
                           int channel, int rssi, const char *type, bool is_ble)
{
    if (!lock()) return ESP_FAIL;
    if (!s_stats.running || !s_file) { unlock(); return ESP_ERR_INVALID_STATE; }

    s_stats.observations++;
    if (!mark_seen(addr, is_ble ? 1 : 0)) { unlock(); return ESP_OK; }  /* repeat */

    char mac[18], esc[ROW_MAX], ts[32];
    mac_str(addr, mac);
    csv_escape(name ? name : "", esc, sizeof(esc));
    stamp(ts, sizeof(ts));

    double lat = s_have_fix ? s_lat : 0.0;
    double lon = s_have_fix ? s_lon : 0.0;
    double alt = s_have_fix ? s_alt : 0.0;
    double acc = s_have_fix ? s_hdop : 0.0;

    int n = fprintf(s_file, "%s,%s,%s,%s,%d,%d,%.6f,%.6f,%.1f,%.1f,%s\n",
                    mac, esc, auth, ts, channel, rssi, lat, lon, alt, acc, type);
    if (n < 0) {
        s_stats.sd_error = true;
        s_stats.dropped++;
        unlock();
        return ESP_FAIL;
    }
    if (is_ble) s_stats.ble_unique++; else s_stats.wifi_unique++;

    /* Feed the live UI: newest discovery first, plus graph inputs. */
    wardrive_dev_t d = {
        .rssi = (int8_t)rssi,
        .channel = (uint8_t)channel,
        .is_ble = is_ble,
        .t_s = (uint32_t)((esp_timer_get_time() - s_start_us) / 1000000),
    };
    memcpy(d.addr, addr, 6);
    snprintf(d.name, sizeof(d.name), "%s", (name && *name) ? name : "");
    feed_push(&d);
    rssi_bin((int8_t)rssi);
    if (s_sweep_new < 255) s_sweep_new++;
    s_seq++;
    s_hit = true;

    /* Flush every so often so a yank of the card loses little. */
    if ((s_stats.wifi_unique + s_stats.ble_unique) % 16 == 0) fflush(s_file);
    unlock();
    return ESP_OK;
}

esp_err_t wardrive_log_wifi(const uint8_t bssid[6], const char *ssid,
                            uint8_t authmode, uint8_t channel, int8_t rssi)
{
    return write_row(bssid, ssid, auth_field(authmode), channel, rssi, "WIFI", false);
}

esp_err_t wardrive_log_ble(const uint8_t addr[6], const char *name, int8_t rssi)
{
    return write_row(addr, name, "[BLE]", 0, rssi, "BLE", true);
}
