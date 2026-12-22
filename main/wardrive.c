#include "wardrive.h"

#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "board_config.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "rf_intel.h"
#include "sdcard.h"

static const char *TAG = "wardrive";

#define SEEN_HASH_SLOTS 65536U   /* power of 2; 512 KiB of slots in PSRAM      */
#define SEEN_MAX        32768U   /* 50% load factor before rolling auto-reset  */
#define ROW_MAX         320      /* 32-octet SSID escaped + every other field  */
#define ALERTS_PATH     SD_MOUNT_POINT "/alerts.csv"

/* A dedupe key: the 6-byte address plus a type tag so a Wi-Fi BSSID, BLE
 * address, or 802.15.4 node ID that happen to collide are counted separately. */
typedef struct __attribute__((packed)) {
    uint8_t addr[6];
    uint8_t type;                /* 0 = Wi-Fi, 1 = BLE, 2 = Zigbee/802.15.4 */
    uint8_t used;
} seen_key_t;

static SemaphoreHandle_t s_lock;
static FILE             *s_file;
static seen_key_t       *s_seen;
static size_t            s_seen_count;
static int64_t           s_start_us;
static int64_t           s_last_sync_us;
static wardrive_stats_t  s_stats;

/* Current GPS fix & UTC time anchor. Guarded by s_lock, so write_row() reads
 * them directly. Zeroed until the GPS task reports a fix / valid RMC clock. */
static double  s_lat, s_lon, s_alt, s_hdop;
static bool    s_have_fix;
static time_t  s_utc_epoch;
static int64_t s_utc_anchor_us;
static bool    s_have_utc;

/* Live feed state, all under s_lock. */
static wardrive_dev_t      s_feed[WARDRIVE_FEED_MAX];
static size_t              s_feed_count;   /* valid entries, newest at index 0 */
static wardrive_dev_t      s_tab_feeds[4][WARDRIVE_TAB_FEED_MAX];
static size_t              s_tab_counts[4];
static wardrive_spectrum_t s_spec;
static uint32_t            s_seq;
static bool                s_hit;
static uint8_t             s_act[WARDRIVE_ACT_MAX];
static size_t              s_act_count;
static uint8_t             s_sweep_new;    /* new finds in the sweep in progress */
static uint16_t            s_rssi_bins[WARDRIVE_RSSI_BINS];

/* Newest-first insert into a bounded ring buffer; oldest entry falls off. */
static void ring_push(wardrive_dev_t *arr, size_t *cnt, size_t max_len,
                      const wardrive_dev_t *d)
{
    size_t keep = *cnt < max_len ? *cnt : max_len - 1;
    if (keep > 0) memmove(&arr[1], &arr[0], keep * sizeof(arr[0]));
    arr[0] = *d;
    if (*cnt < max_len) (*cnt)++;
}

static void feed_push(const wardrive_dev_t *d)
{
    ring_push(s_feed, &s_feed_count, WARDRIVE_FEED_MAX, d);
    if (d->is_zigbee) {
        ring_push(s_tab_feeds[WARDRIVE_KIND_ZIGBEE], &s_tab_counts[WARDRIVE_KIND_ZIGBEE],
                  WARDRIVE_TAB_FEED_MAX, d);
    } else if (!d->is_ble) {
        ring_push(s_tab_feeds[WARDRIVE_KIND_WIFI], &s_tab_counts[WARDRIVE_KIND_WIFI],
                  WARDRIVE_TAB_FEED_MAX, d);
    } else {
        ring_push(s_tab_feeds[WARDRIVE_KIND_BLE], &s_tab_counts[WARDRIVE_KIND_BLE],
                  WARDRIVE_TAB_FEED_MAX, d);
        if (d->is_matter) {
            ring_push(s_tab_feeds[WARDRIVE_KIND_MATTER], &s_tab_counts[WARDRIVE_KIND_MATTER],
                      WARDRIVE_TAB_FEED_MAX, d);
        }
    }
}

static int wifi5_bin(uint8_t ch)
{
    if (ch <= 36) return 0;
    if (ch >= 165) return 15;
    int b = (int)(ch - 36) * 15 / (165 - 36);
    if (b < 0) b = 0;
    if (b > 15) b = 15;
    return b;
}

static void spectrum_reset(void)
{
    memset(&s_spec, 0, sizeof(s_spec));
    for (int i = 0; i < 14; i++) s_spec.wifi24_peak[i] = -100;
    for (int i = 0; i < 16; i++) {
        s_spec.wifi5_peak[i] = -100;
        s_spec.zig_peak[i]   = -100;
    }
}

static void spectrum_note(uint8_t kind, int channel, int8_t rssi, bool is_new)
{
    if (kind == 0) {
        if (channel >= 1 && channel <= 14) {
            int idx = channel - 1;
            if (rssi > s_spec.wifi24_peak[idx]) s_spec.wifi24_peak[idx] = rssi;
            if (is_new && s_spec.wifi24_cnt[idx] < 255) s_spec.wifi24_cnt[idx]++;
        } else if (channel > 14) {
            int idx = wifi5_bin((uint8_t)channel);
            if (rssi > s_spec.wifi5_peak[idx]) s_spec.wifi5_peak[idx] = rssi;
            if (is_new && s_spec.wifi5_cnt[idx] < 255) s_spec.wifi5_cnt[idx]++;
        }
    } else if (kind == 1) {
        if (is_new) {
            if (rssi >= -60)      s_spec.ble_near++;
            else if (rssi >= -78) s_spec.ble_mid++;
            else                  s_spec.ble_far++;
        }
    } else if (kind == 2) {
        if (channel >= 11 && channel <= 26) {
            int idx = channel - 11;
            if (rssi > s_spec.zig_peak[idx]) s_spec.zig_peak[idx] = rssi;
            if (is_new && s_spec.zig_cnt[idx] < 255) s_spec.zig_cnt[idx]++;
        }
    }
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

static uint32_t seen_hash_key(const uint8_t addr[6], uint8_t type)
{
    uint32_t h = 2166136261U ^ type;
    for (int i = 0; i < 6; i++) {
        h ^= addr[i];
        h *= 16777619U;
    }
    return h & (SEEN_HASH_SLOTS - 1U);
}

/* O(1) open-addressing hash table lookup + insert. Returns true if new.
 * Rolls over cleanly when SEEN_MAX is hit so long drives never stop logging. */
static bool mark_seen(const uint8_t addr[6], uint8_t type)
{
    if (!s_seen) return false;
    if (s_seen_count >= SEEN_MAX) {
        memset(s_seen, 0, sizeof(seen_key_t) * SEEN_HASH_SLOTS);
        s_seen_count = 0;
        ESP_LOGI(TAG, "seen table reset at %u entries", (unsigned)SEEN_MAX);
    }

    uint32_t slot = seen_hash_key(addr, type);
    for (uint32_t probe = 0; probe < SEEN_HASH_SLOTS; probe++) {
        uint32_t idx = (slot + probe) & (SEEN_HASH_SLOTS - 1U);
        seen_key_t *e = &s_seen[idx];
        if (!e->used) {
            memcpy(e->addr, addr, 6);
            e->type = type;
            e->used = 1;
            s_seen_count++;
            return true;
        }
        if (e->type == type && memcmp(e->addr, addr, 6) == 0) {
            return false;
        }
    }
    return false;
}

/* WiGLE keys off the first bracketed capability token; we only have the
 * summarised authmode, so emit the closest canonical spelling. */
static const char *auth_field(uint8_t authmode)
{
    switch (authmode) {
    case 0:  return "[ESS]";                                /* WIFI_AUTH_OPEN          */
    case 1:  return "[WEP][ESS]";                           /* WIFI_AUTH_WEP           */
    case 2:  return "[WPA-PSK-CCMP+TKIP][ESS]";             /* WIFI_AUTH_WPA_PSK       */
    case 3:  return "[WPA2-PSK-CCMP][ESS]";                 /* WIFI_AUTH_WPA2_PSK      */
    case 4:  return "[WPA-PSK-CCMP+TKIP][WPA2-PSK-CCMP][ESS]"; /* WIFI_AUTH_WPA_WPA2_PSK */
    case 6:  return "[WPA3-SAE-CCMP][ESS]";                 /* WIFI_AUTH_WPA3_PSK      */
    case 7:  return "[WPA2-PSK-CCMP][WPA3-SAE-CCMP][ESS]";  /* WIFI_AUTH_WPA2_WPA3_PSK */
    case 9:  return "[WPA3-OWE-CCMP][ESS]";                 /* WIFI_AUTH_OWE           */
    default: return "[WPA2-PSK-CCMP][ESS]";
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

/* Pure-C Howard Hinnant civil-date -> days since 1970-01-01 (no TZ deps). */
static int64_t days_from_civil(int y, int m, int d)
{
    y -= (m <= 2);
    int era = (y >= 0 ? y : y - 399) / 400;
    unsigned yoe = (unsigned)(y - era * 400);
    unsigned doy = (153U * (unsigned)(m + (m > 2 ? -3 : 9)) + 2U) / 5U + (unsigned)d - 1U;
    unsigned doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    return (int64_t)era * 146097LL + (int64_t)doe - 719468LL;
}

/* WiGLE "FirstSeen" wants a UTC timestamp. Use the GPS UTC clock anchor once
 * RMC delivers a valid date+time; otherwise fall back to boot-relative epoch. */
static void stamp(char *out, size_t sz)
{
    if (s_have_utc) {
        time_t cur = s_utc_epoch + (time_t)((esp_timer_get_time() - s_utc_anchor_us) / 1000000LL);
        struct tm tm;
        if (gmtime_r(&cur, &tm)) {
            snprintf(out, sz, "%04d-%02d-%02d %02d:%02d:%02d",
                     tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
                     tm.tm_hour, tm.tm_min, tm.tm_sec);
            return;
        }
    }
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
        s_seen = heap_caps_calloc(SEEN_HASH_SLOTS, sizeof(seen_key_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s_seen) s_seen = calloc(SEEN_HASH_SLOTS, sizeof(seen_key_t));
        if (!s_seen) return ESP_ERR_NO_MEM;
    }
    if (!lock()) return ESP_FAIL;
    if (s_stats.running) { unlock(); return ESP_OK; }

    char path[96], fname[sizeof(s_stats.file)];
    /* Pick the first unused sequential filename so reboots never overwrite
     * previous drive logs on the SD card. */
    bool picked = false;
    for (uint32_t seq = 1; seq <= 9999; seq++) {
        snprintf(fname, sizeof(fname), "wardrive-%04lu.csv", (unsigned long)seq);
        snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, fname);
        struct stat st;
        if (stat(path, &st) != 0) {
            picked = true;
            break;
        }
    }
    if (!picked) {
        snprintf(fname, sizeof(fname), "wardrive-%08lx.csv",
                 (unsigned long)(esp_timer_get_time() / 1000000));
        snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, fname);
    }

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
    fsync(fileno(s_file));

    memset(s_seen, 0, sizeof(seen_key_t) * SEEN_HASH_SLOTS);
    s_seen_count = 0;
    s_feed_count = 0;
    memset(s_tab_counts, 0, sizeof(s_tab_counts));
    spectrum_reset();
    s_act_count  = 0;
    s_sweep_new  = 0;
    s_seq        = 0;
    s_hit        = false;
    memset(s_rssi_bins, 0, sizeof(s_rssi_bins));
    s_start_us   = esp_timer_get_time();
    s_last_sync_us = s_start_us;
    memset(&s_stats.wifi_unique, 0, sizeof(wardrive_stats_t) - offsetof(wardrive_stats_t, wifi_unique));
    snprintf(s_stats.file, sizeof(s_stats.file), "%s", fname);
    s_stats.running  = true;
    s_stats.sd_error = false;
    unlock();
    ESP_LOGI(TAG, "logging to %s", path);
    return ESP_OK;
}

esp_err_t wardrive_stop(void)
{
    if (!lock()) return ESP_FAIL;
    if (s_file) { fflush(s_file); fsync(fileno(s_file)); fclose(s_file); s_file = NULL; }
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

size_t wardrive_recent_kind(wardrive_kind_t kind, wardrive_dev_t *out, size_t max)
{
    if ((int)kind < 0 || (int)kind >= 4 || !out || max == 0) return 0;
    size_t n = 0;
    if (lock()) {
        size_t avail = s_tab_counts[kind];
        n = avail < max ? avail : max;
        if (n > 0) memcpy(out, s_tab_feeds[kind], n * sizeof(out[0]));
        unlock();
    }
    return n;
}

void wardrive_get_spectrum(wardrive_spectrum_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (lock()) {
        *out = s_spec;
        unlock();
    }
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

void wardrive_set_utc(int year, int month, int day, int hour, int min, int sec)
{
    if (year < 2020 || year > 2099 ||
        month < 1 || month > 12 ||
        day < 1 || day > 31 ||
        hour < 0 || hour > 23 ||
        min < 0 || min > 59 ||
        sec < 0 || sec > 59) {
        return;
    }
    int64_t days = days_from_civil(year, month, day);
    time_t epoch = (time_t)(days * 86400LL +
                            (int64_t)hour * 3600LL +
                            (int64_t)min * 60LL +
                            (int64_t)sec);
    if (!lock()) return;
    s_utc_epoch     = epoch;
    s_utc_anchor_us = esp_timer_get_time();
    s_have_utc      = true;
    unlock();
}

bool wardrive_has_fix(void)
{
    bool r = false;
    if (lock()) { r = s_have_fix; unlock(); }
    return r;
}

bool wardrive_get_position(double *lat, double *lon)
{
    bool r = false;
    if (lock()) {
        if (s_have_fix) {
            if (lat) *lat = s_lat;
            if (lon) *lon = s_lon;
            r = true;
        }
        unlock();
    }
    return r;
}

void wardrive_log_alert(const char *category, const char *detail, int metric)
{
    if (!sdcard_mounted()) return;
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) return;
    }
    if (!lock()) return;

    struct stat st;
    bool need_hdr = (stat(ALERTS_PATH, &st) != 0 || st.st_size == 0);
    FILE *f = fopen(ALERTS_PATH, "a");
    if (f) {
        if (need_hdr) {
            fprintf(f, "UptimeSec,Lat,Lon,HasFix,Category,Metric,Detail\n");
        }
        char esc[ROW_MAX];
        csv_escape(detail ? detail : "", esc, sizeof(esc));
        uint32_t up_s = (uint32_t)(esp_timer_get_time() / 1000000LL);
        fprintf(f, "%lu,%.6f,%.6f,%d,%s,%d,%s\n",
                (unsigned long)up_s,
                s_have_fix ? s_lat : 0.0,
                s_have_fix ? s_lon : 0.0,
                s_have_fix ? 1 : 0,
                category ? category : "ALERT",
                metric,
                esc);
        fflush(f);
        fsync(fileno(f));
        fclose(f);
    }
    unlock();
}

static esp_err_t write_row(const uint8_t addr[6], const char *name, const char *auth,
                           uint8_t authmode, int channel, int rssi, const char *type,
                           uint8_t kind, bool is_matter)
{
    if (!lock()) return ESP_FAIL;
    if (!s_stats.running || !s_file) { unlock(); return ESP_ERR_INVALID_STATE; }

    s_stats.observations++;
    bool is_new = mark_seen(addr, kind);
    spectrum_note(kind, channel, (int8_t)rssi, is_new);
    if (!is_new) { unlock(); return ESP_OK; }  /* repeat */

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
    if (kind == 0) {
        s_stats.wifi_unique++;
        if (channel > 14) s_stats.wifi_5g_unique++;
    } else if (kind == 1) {
        s_stats.ble_unique++;
        if (is_matter) s_stats.matter_unique++;
    } else if (kind == 2) {
        s_stats.zigbee_unique++;
    }

    /* Feed the live UI: newest discovery first, plus graph inputs. */
    wardrive_dev_t d = {
        .rssi = (int8_t)rssi,
        .channel = (uint8_t)channel,
        .auth = authmode,
        .is_ble = (kind == 1),
        .is_matter = (kind == 1 && is_matter),
        .is_zigbee = (kind == 2),
        .t_s = (uint32_t)((esp_timer_get_time() - s_start_us) / 1000000),
    };
    memcpy(d.addr, addr, 6);
    snprintf(d.name, sizeof(d.name), "%s", (name && *name) ? name : "");
    feed_push(&d);
    rssi_bin((int8_t)rssi);
    if (s_sweep_new < 255) s_sweep_new++;
    s_seq++;
    s_hit = true;

    /* Flush + fsync regularly so FAT32 updates file size even on sudden power loss. */
    int64_t now_us = esp_timer_get_time();
    if (((s_stats.wifi_unique + s_stats.ble_unique + s_stats.zigbee_unique) % 16 == 0) ||
        (now_us - s_last_sync_us) >= 15000000LL) {
        fflush(s_file);
        fsync(fileno(s_file));
        s_last_sync_us = now_us;
    }
    unlock();
    return ESP_OK;
}

esp_err_t wardrive_log_wifi(const uint8_t bssid[6], const char *ssid,
                            uint8_t authmode, uint8_t channel, int8_t rssi)
{
    return wardrive_log_wifi_src(0, bssid, ssid, authmode, channel, rssi);
}

esp_err_t wardrive_log_wifi_src(uint8_t source_id, const uint8_t bssid[6],
                                const char *ssid, uint8_t authmode,
                                uint8_t channel, int8_t rssi)
{
    rf_intel_ingest_src(source_id, RF_KIND_WIFI, bssid, ssid, authmode, channel, rssi, false);
    return write_row(bssid, ssid, auth_field(authmode), authmode, channel, rssi, "WIFI", 0, false);
}

esp_err_t wardrive_log_ble(const uint8_t addr[6], const char *name, int8_t rssi,
                           bool is_matter)
{
    return wardrive_log_ble_src(0, addr, name, rssi, is_matter);
}

esp_err_t wardrive_log_ble_src(uint8_t source_id, const uint8_t addr[6],
                               const char *name, int8_t rssi, bool is_matter)
{
    rf_intel_ingest_src(source_id, RF_KIND_BLE, addr, name, 0, 0, rssi, is_matter);
    return write_row(addr, name, "[BLE]", 0, 0, rssi, "BLE", 1, is_matter);
}

esp_err_t wardrive_log_zigbee(const uint8_t id[6], const char *label,
                              uint8_t channel, int8_t rssi)
{
    rf_intel_ingest(RF_KIND_ZIGBEE, id, label, 0, channel, rssi, false);
    return write_row(id, label, "[802.15.4]", 0, channel, rssi, "ZIGBEE", 2, false);
}
