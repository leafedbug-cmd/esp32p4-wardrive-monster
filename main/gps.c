#include "gps.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "board_config.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "wardrive.h"

static const char *TAG = "gps";

#define GPS_RAW_RING_LEN 16
#define GPS_GSV_SLOTS    5 /* 0=GP, 1=BD/GB, 2=GL, 3=GA, 4=GN */
#define GPS_GSV_EXPIRE_US 6000000LL

typedef struct {
    uint8_t view;
    uint8_t sig_cur;
    uint8_t sig_acc;
    uint8_t max_snr_cur;
    uint8_t max_snr_acc;
    uint8_t sat_n_acc;
    uint8_t sat_n_cur;
    uint8_t prn_acc[8];
    uint8_t snr_acc[8];
    uint8_t prn_cur[8];
    uint8_t snr_cur[8];
    int64_t last_us;
} gsv_slot_t;

static portMUX_TYPE      s_mux = portMUX_INITIALIZER_UNLOCKED;

static volatile int64_t  s_last_nmea_us;
static volatile int64_t  s_last_gga_fix_us;
static volatile int64_t  s_last_rmc_fix_us;
static volatile uint32_t s_rx_bytes;
static volatile uint32_t s_gga_cnt;
static volatile uint32_t s_rmc_cnt;
static volatile uint32_t s_gsv_cnt;
static volatile uint32_t s_txt_cnt;
static volatile uint32_t s_bad_cksum;
static volatile uint8_t  s_gga_fix_qual;
static volatile uint8_t  s_sats_tracked;
static volatile double   s_last_hdop;
static volatile double   s_last_alt;
static volatile double   s_last_lat;
static volatile double   s_last_lon;
static volatile int      s_active_pin = GPS_PIN_RX;
static volatile int      s_active_baud = GPS_BAUD;

static gsv_slot_t        s_gsv[GPS_GSV_SLOTS];
static char              s_ant_status[24];
static char              s_raw_ring[GPS_RAW_RING_LEN][GPS_RAW_LINE_MAX];
static size_t            s_raw_head;
static size_t            s_raw_count;

static char              s_seen_txt[8][48];
static uint8_t           s_seen_txt_cnt;
static bool              s_logged_online;
static bool              s_logged_fix;

static void record_raw_line(const char *prefix, const char *body)
{
    portENTER_CRITICAL(&s_mux);
    snprintf(s_raw_ring[s_raw_head], GPS_RAW_LINE_MAX, "%s%s", prefix, body);
    s_raw_head = (s_raw_head + 1U) % GPS_RAW_RING_LEN;
    if (s_raw_count < GPS_RAW_RING_LEN) s_raw_count++;
    portEXIT_CRITICAL(&s_mux);
}

static int hex_nib(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

/* Verify NMEA-0183 XOR checksum between '$' (already stripped) and '*XX'. */
static bool nmea_checksum_ok(const char *body)
{
    const char *star = strchr(body, '*');
    if (!star || !star[1] || !star[2]) return false;
    int hi = hex_nib(star[1]);
    int lo = hex_nib(star[2]);
    if (hi < 0 || lo < 0) return false;
    uint8_t sum = 0;
    for (const char *p = body; p < star; p++) {
        sum ^= (uint8_t)(*p);
    }
    return sum == (uint8_t)((hi << 4) | lo);
}

/* Convert an NMEA ddmm.mmmm field + hemisphere to signed decimal degrees. */
static double nmea_coord(const char *field, char hemi)
{
    if (!field || !*field) return 0.0;
    double raw = atof(field);
    double deg = (double)((int)(raw / 100));
    double min = raw - deg * 100.0;
    double val = deg + min / 60.0;
    if (hemi == 'S' || hemi == 'W') val = -val;
    return val;
}

/* Split a sentence into comma fields in place. Returns the field count. */
static int split(char *s, char **f, int max)
{
    int n = 0;
    f[n++] = s;
    for (; *s && n < max; s++) {
        if (*s == ',') { *s = '\0'; f[n++] = s + 1; }
        else if (*s == '*') { *s = '\0'; break; }
    }
    return n;
}

static int gsv_slot_for_type(const char *type)
{
    if (strncmp(type, "GP", 2) == 0) return 0;
    if (strncmp(type, "BD", 2) == 0 || strncmp(type, "GB", 2) == 0) return 1;
    if (strncmp(type, "GL", 2) == 0) return 2;
    if (strncmp(type, "GA", 2) == 0) return 3;
    if (strncmp(type, "GN", 2) == 0) return 4;
    return -1;
}

static void note_fix_acquired(double lat, double lon, double hdop, const char *src)
{
    if (!s_logged_fix) {
        s_logged_fix = true;
        ESP_LOGI(TAG, "GPS fix acquired (%s): %.6f, %.6f (sats=%u hdop=%.1f)",
                 src, lat, lon, (unsigned)s_sats_tracked, hdop);
    }
}

/* GGA: fix quality, sats, HDOP, altitude (and fix fallback).
 * GSV: sats in view + SNR per constellation.
 * TXT: module boot/firmware/antenna status.
 * RMC: valid fix + lat/lon. */
static void handle_sentence(char *s)
{
    static double last_alt = 0.0, last_hdop = 0.0;
    int64_t now = esp_timer_get_time();

    if (!nmea_checksum_ok(s)) {
        s_bad_cksum++;
        record_raw_line("[BAD]$", s);
        return;
    }

    record_raw_line("$", s);
    s_last_nmea_us = now;

    char *f[24];
    int n = split(s, f, 24);
    if (n < 1) return;

    const char *type = f[0];
    if (!s_logged_online) {
        s_logged_online = true;
        ESP_LOGI(TAG, "NMEA stream online (%s)", type);
    }

    if (strstr(type, "GGA") && n >= 10) {
        s_gga_cnt++;
        int qual = (f[6] && *f[6]) ? atoi(f[6]) : 0;
        s_gga_fix_qual = (uint8_t)(qual < 0 ? 0 : (qual > 9 ? 9 : qual));
        if (f[7] && *f[7]) {
            int st = atoi(f[7]);
            s_sats_tracked = (uint8_t)(st < 0 ? 0 : (st > 99 ? 99 : st));
        }
        last_hdop = (f[8] && *f[8]) ? atof(f[8]) : last_hdop;
        last_alt  = (f[9] && *f[9]) ? atof(f[9]) : last_alt;
        s_last_hdop = last_hdop;
        s_last_alt  = last_alt;

        if (qual >= 1 && f[2] && f[2][0] && f[3] && f[3][0] &&
            f[4] && f[4][0] && f[5] && f[5][0]) {
            double lat = nmea_coord(f[2], f[3][0]);
            double lon = nmea_coord(f[4], f[5][0]);
            s_last_lat = lat;
            s_last_lon = lon;
            s_last_gga_fix_us = now;
            wardrive_set_position(lat, lon, last_alt, last_hdop, true);
            note_fix_acquired(lat, lon, last_hdop, "GGA");
        } else if (qual == 0 && (now - s_last_rmc_fix_us) > 3000000LL) {
            s_logged_fix = false;
            wardrive_set_position(0, 0, 0, 0, false);
        }
    } else if (strstr(type, "GSV") && n >= 4) {
        s_gsv_cnt++;
        int slot_idx = gsv_slot_for_type(type);
        if (slot_idx >= 0) {
            int total_msgs = (f[1] && *f[1]) ? atoi(f[1]) : 1;
            int msg_num    = (f[2] && *f[2]) ? atoi(f[2]) : 1;
            int sv         = (f[3] && *f[3]) ? atoi(f[3]) : 0;
            uint8_t view   = (uint8_t)(sv < 0 ? 0 : (sv > 64 ? 64 : sv));

            portENTER_CRITICAL(&s_mux);
            gsv_slot_t *sl = &s_gsv[slot_idx];
            sl->view = view;
            sl->last_us = now;
            if (msg_num <= 1) {
                sl->sig_acc = 0;
                sl->max_snr_acc = 0;
                sl->sat_n_acc = 0;
            }
            for (int idx = 4; idx + 3 < n; idx += 4) {
                int prn = (f[idx] && *f[idx]) ? atoi(f[idx]) : 0;
                int snr = (f[idx + 3] && *f[idx + 3]) ? atoi(f[idx + 3]) : 0;
                if (snr < 0) snr = 0;
                if (snr > 99) snr = 99;
                if (snr > 0) {
                    if (sl->sig_acc < 99) sl->sig_acc++;
                    if ((uint8_t)snr > sl->max_snr_acc) sl->max_snr_acc = (uint8_t)snr;
                }
                if ((prn > 0 || snr > 0) && sl->sat_n_acc < 8) {
                    sl->prn_acc[sl->sat_n_acc] = (uint8_t)(prn > 255 ? 255 : (prn < 0 ? 0 : prn));
                    sl->snr_acc[sl->sat_n_acc] = (uint8_t)snr;
                    sl->sat_n_acc++;
                }
            }
            if (sl->max_snr_acc > sl->max_snr_cur) {
                sl->max_snr_cur = sl->max_snr_acc;
            }
            if (msg_num >= total_msgs || total_msgs <= 1) {
                sl->sig_cur = sl->sig_acc;
                sl->max_snr_cur = sl->max_snr_acc;
                sl->sat_n_cur = sl->sat_n_acc;
                memcpy(sl->prn_cur, sl->prn_acc, sl->sat_n_acc);
                memcpy(sl->snr_cur, sl->snr_acc, sl->sat_n_acc);
            }
            portEXIT_CRITICAL(&s_mux);
        }
    } else if (strstr(type, "TXT") && n >= 5 && f[4] && f[4][0]) {
        s_txt_cnt++;
        bool already = false;
        for (uint8_t i = 0; i < s_seen_txt_cnt; i++) {
            if (strncmp(s_seen_txt[i], f[4], sizeof(s_seen_txt[0]) - 1) == 0) {
                already = true;
                break;
            }
        }
        if (!already && s_seen_txt_cnt < 8) {
            snprintf(s_seen_txt[s_seen_txt_cnt], sizeof(s_seen_txt[0]), "%s", f[4]);
            s_seen_txt_cnt++;
            ESP_LOGI(TAG, "GPS TXT: %s", f[4]);
        }
        if (strstr(f[4], "ANT") != NULL) {
            bool changed = false;
            portENTER_CRITICAL(&s_mux);
            if (strncmp(s_ant_status, f[4], sizeof(s_ant_status) - 1) != 0) {
                snprintf(s_ant_status, sizeof(s_ant_status), "%s", f[4]);
                changed = true;
            }
            portEXIT_CRITICAL(&s_mux);
            if (changed) {
                ESP_LOGI(TAG, "GPS module status: %s", f[4]);
            }
        }
    } else if (strstr(type, "RMC") && n >= 7) {
        s_rmc_cnt++;
        if (n >= 10 && f[1] && strlen(f[1]) >= 6 && f[9] && strlen(f[9]) >= 6) {
            const char *t = f[1], *d = f[9];
            bool digits_ok = true;
            for (int i = 0; i < 6; i++) {
                if (t[i] < '0' || t[i] > '9' || d[i] < '0' || d[i] > '9') {
                    digits_ok = false;
                    break;
                }
            }
            if (digits_ok) {
                int hh = (t[0] - '0') * 10 + (t[1] - '0');
                int mi = (t[2] - '0') * 10 + (t[3] - '0');
                int ss = (t[4] - '0') * 10 + (t[5] - '0');
                int dd = (d[0] - '0') * 10 + (d[1] - '0');
                int mm = (d[2] - '0') * 10 + (d[3] - '0');
                int yy = (d[4] - '0') * 10 + (d[5] - '0');
                wardrive_set_utc(2000 + yy, mm, dd, hh, mi, ss);
            }
        }
        bool valid = (f[2] && f[2][0] == 'A' &&
                      f[3] && f[3][0] && f[4] && f[4][0] &&
                      f[5] && f[5][0] && f[6] && f[6][0]);
        if (valid) {
            double lat = nmea_coord(f[3], f[4][0]);
            double lon = nmea_coord(f[5], f[6][0]);
            s_last_lat = lat;
            s_last_lon = lon;
            s_last_rmc_fix_us = now;
            wardrive_set_position(lat, lon, last_alt, last_hdop, true);
            note_fix_acquired(lat, lon, last_hdop, "RMC");
        } else if ((now - s_last_gga_fix_us) > 3000000LL) {
            s_logged_fix = false;
            wardrive_set_position(0, 0, 0, 0, false);
        }
    }
}

static void gps_task(void *arg)
{
    (void)arg;
    uint8_t  buf[256];
    char     line[128];
    size_t   li = 0;

    static const gpio_num_t cand_pins[] = { GPS_PIN_RX, GPS_PIN_TX };
    static const int cand_bauds[] = { GPS_BAUD, 38400, 115200 };
    size_t pin_idx = 0, baud_idx = 0;
    int64_t last_try_us = esp_timer_get_time();

    for (;;) {
        int len = uart_read_bytes(GPS_UART_NUM, buf, sizeof(buf), pdMS_TO_TICKS(200));
        if (len > 0) s_rx_bytes += (uint32_t)len;

        for (int i = 0; i < len; i++) {
            char c = (char)buf[i];
            if (c == '$') { li = 0; line[li++] = c; }
            else if (c == '\n' || c == '\r') {
                if (li > 6) { line[li] = '\0'; handle_sentence(line + 1); }
                li = 0;
            } else if (li > 0 && li < sizeof(line) - 1) {
                line[li++] = c;
            }
        }

        /* Auto-recover if TX/RX wires are swapped or a 38400/115200 module is attached */
        if (!gps_online() && (esp_timer_get_time() - last_try_us) >= 2500000LL) {
            baud_idx++;
            if (baud_idx >= sizeof(cand_bauds) / sizeof(cand_bauds[0])) {
                baud_idx = 0;
                pin_idx = (pin_idx + 1U) % (sizeof(cand_pins) / sizeof(cand_pins[0]));
            }
            s_active_baud = cand_bauds[baud_idx];
            s_active_pin  = (int)cand_pins[pin_idx];
            uart_set_baudrate(GPS_UART_NUM, cand_bauds[baud_idx]);
            uart_set_pin(GPS_UART_NUM, UART_PIN_NO_CHANGE, cand_pins[pin_idx],
                         UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
            uart_flush_input(GPS_UART_NUM);
            li = 0;
            last_try_us = esp_timer_get_time();
        }
    }
}

esp_err_t gps_start(void)
{
    gpio_config_t in_cfg = {
        .pin_bit_mask = (1ULL << GPS_PIN_RX) | (1ULL << GPS_PIN_TX),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
    };
    gpio_config(&in_cfg);

    uart_config_t cfg = {
        .baud_rate  = GPS_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(GPS_UART_NUM, 2048, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(GPS_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(GPS_UART_NUM, UART_PIN_NO_CHANGE, GPS_PIN_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    s_active_pin  = GPS_PIN_RX;
    s_active_baud = GPS_BAUD;
    xTaskCreatePinnedToCore(gps_task, "gps", 4096, NULL, 3, NULL, 1);
    ESP_LOGI(TAG, "GPS UART%d up @ %d baud (RX=GPIO%d TX=GPIO%d)",
             GPS_UART_NUM, GPS_BAUD, GPS_PIN_RX, GPS_PIN_TX);
    return ESP_OK;
}

bool gps_online(void)
{
    int64_t last = s_last_nmea_us;
    if (last == 0) return false;
    return (esp_timer_get_time() - last) < 5000000LL;
}

uint32_t gps_rx_bytes(void)
{
    return s_rx_bytes;
}

uint8_t gps_sats_tracked(void)
{
    return s_sats_tracked;
}

static void gsv_totals(uint8_t *out_view, uint8_t *out_sig, uint8_t *out_max_snr)
{
    int64_t now = esp_timer_get_time();
    uint16_t tot_view = 0;
    uint16_t tot_sig = 0;
    uint8_t peak = 0;

    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < GPS_GSV_SLOTS; i++) {
        if (s_gsv[i].last_us > 0 && (now - s_gsv[i].last_us) <= GPS_GSV_EXPIRE_US) {
            tot_view += s_gsv[i].view;
            tot_sig  += s_gsv[i].sig_cur;
            if (s_gsv[i].max_snr_cur > peak) peak = s_gsv[i].max_snr_cur;
        }
    }
    portEXIT_CRITICAL(&s_mux);

    uint8_t trk = s_sats_tracked;
    if (trk > tot_view) tot_view = trk;
    if (out_view)    *out_view    = (uint8_t)(tot_view > 99 ? 99 : tot_view);
    if (out_sig)     *out_sig     = (uint8_t)(tot_sig > 99 ? 99 : tot_sig);
    if (out_max_snr) *out_max_snr = peak;
}

uint8_t gps_sats_in_view(void)
{
    uint8_t v = 0;
    gsv_totals(&v, NULL, NULL);
    return v;
}

uint8_t gps_sats_with_snr(void)
{
    uint8_t s = 0;
    gsv_totals(NULL, &s, NULL);
    return s;
}

uint8_t gps_max_snr(void)
{
    uint8_t m = 0;
    gsv_totals(NULL, NULL, &m);
    return m;
}

void gps_antenna_status(char *out, size_t sz)
{
    if (!out || sz == 0) return;
    portENTER_CRITICAL(&s_mux);
    snprintf(out, sz, "%s", s_ant_status);
    portEXIT_CRITICAL(&s_mux);
}

void gps_get_diag(gps_diag_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->online       = gps_online();
    out->has_fix      = wardrive_has_fix();
    out->rx_pin       = s_active_pin;
    out->baud         = s_active_baud;
    out->rx_bytes     = s_rx_bytes;
    out->gga_cnt      = s_gga_cnt;
    out->rmc_cnt      = s_rmc_cnt;
    out->gsv_cnt      = s_gsv_cnt;
    out->txt_cnt      = s_txt_cnt;
    out->bad_cksum    = s_bad_cksum;
    out->fix_qual     = s_gga_fix_qual;
    out->sats_tracked = s_sats_tracked;
    out->hdop         = s_last_hdop;
    out->alt_m        = s_last_alt;
    out->lat          = s_last_lat;
    out->lon          = s_last_lon;
    gsv_totals(&out->sats_in_view, &out->sats_with_snr, &out->max_snr);

    static const char k_sys_ch[GPS_GSV_SLOTS] = { 'G', 'B', 'R', 'E', 'N' };
    int64_t now = esp_timer_get_time();
    uint8_t cand_prn[40];
    uint8_t cand_snr[40];
    char    cand_sys[40];
    uint8_t cand_n = 0;

    portENTER_CRITICAL(&s_mux);
    for (int i = 0; i < GPS_GSV_SLOTS; i++) {
        if (s_gsv[i].last_us > 0 && (now - s_gsv[i].last_us) <= GPS_GSV_EXPIRE_US) {
            for (uint8_t k = 0; k < s_gsv[i].sat_n_cur && cand_n < 40; k++) {
                cand_prn[cand_n] = s_gsv[i].prn_cur[k];
                cand_snr[cand_n] = s_gsv[i].snr_cur[k];
                cand_sys[cand_n] = k_sys_ch[i];
                cand_n++;
            }
        }
    }
    portEXIT_CRITICAL(&s_mux);

    /* Sort strongest SNR first so the top 12 bars show best visible satellites */
    for (uint8_t a = 0; a < cand_n; a++) {
        for (uint8_t b = (uint8_t)(a + 1); b < cand_n; b++) {
            if (cand_snr[b] > cand_snr[a]) {
                uint8_t tp = cand_prn[a]; cand_prn[a] = cand_prn[b]; cand_prn[b] = tp;
                uint8_t ts = cand_snr[a]; cand_snr[a] = cand_snr[b]; cand_snr[b] = ts;
                char    tc = cand_sys[a]; cand_sys[a] = cand_sys[b]; cand_sys[b] = tc;
            }
        }
    }
    out->sat_cnt = cand_n > 12 ? 12 : cand_n;
    for (uint8_t i = 0; i < out->sat_cnt; i++) {
        out->sat_prn[i] = cand_prn[i];
        out->sat_snr[i] = cand_snr[i];
        out->sat_sys[i] = cand_sys[i];
    }

    gps_antenna_status(out->antenna, sizeof(out->antenna));
}

size_t gps_copy_raw_lines(char out[][GPS_RAW_LINE_MAX], size_t max_lines)
{
    if (!out || max_lines == 0) return 0;
    size_t n = 0;
    portENTER_CRITICAL(&s_mux);
    n = s_raw_count < max_lines ? s_raw_count : max_lines;
    size_t start = (s_raw_head + GPS_RAW_RING_LEN - n) % GPS_RAW_RING_LEN;
    for (size_t i = 0; i < n; i++) {
        size_t idx = (start + i) % GPS_RAW_RING_LEN;
        memcpy(out[i], s_raw_ring[idx], GPS_RAW_LINE_MAX);
        out[i][GPS_RAW_LINE_MAX - 1] = '\0';
    }
    portEXIT_CRITICAL(&s_mux);
    return n;
}
