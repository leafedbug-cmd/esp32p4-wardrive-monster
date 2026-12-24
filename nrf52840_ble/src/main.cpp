#include <Arduino.h>
#include <bluefruit.h>
#include <nrf_gpio.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/*
 * Pro Micro nRF52840 (nice!nano / SuperMini) dedicated BLE 5.0 Co-Processor
 * =========================================================================
 * Built on Feather nRF52840 BSP (SoftDevice S140 v6.1.1 @ 0x26000) and
 * remapped to Pro Micro physical pins:
 *   - 017 (P0.17) = TX (PSEL 17) -> ESP32-P4 GPIO27 (UART3 RX)
 *   - 006 (P0.06) = RX (PSEL 6)  <- ESP32-P4 GPIO26 (UART3 TX)
 *   - Blue LED (P0.15) = Arduino pin 24 (active HIGH)
 *
 * Uses raw SoftDevice S140 extended/coded scanner API so we capture:
 *   - 1M PHY + Long-Range Coded PHY (LE 125k / 500k) simultaneously
 *   - Extended Advertising PDUs up to 255 bytes
 *   - Active SCAN_RSP merge into 128-entry MAC cache
 *   - Matter 0xFFF6 + Apple Continuity / AirTag / Flipper / Trackers
 */

#define PRO_MICRO_TX_PIN   29   /* P0.17 ("017" / D2) */
#define PRO_MICRO_RX_PIN   11   /* P0.06 ("006" / TXO) */
#define PRO_MICRO_LED_PIN  24   /* P0.15 ("015" blue LED) */
#define NRF_UART_BAUD      115200

#define REPORT_Q_SIZE      48
#define CACHE_SIZE         128
#define REFRESH_MS         1500
#define HB_INTERVAL_MS     2000

#define MATTER_UUID_LO     0xF6
#define MATTER_UUID_HI     0xFF

typedef struct {
    uint8_t addr[6];       /* MSB-first */
    int8_t  rssi;
    uint8_t primary_phy;
    uint8_t secondary_phy;
    bool    is_ext;
    bool    is_scan_rsp;
    uint8_t len;
    uint8_t data[BLE_GAP_SCAN_BUFFER_EXTENDED_MAX_SUPPORTED];
} ble_raw_pkt_t;

typedef struct {
    bool     used;
    uint8_t  addr[6];
    int8_t   rssi;
    bool     matter;
    bool     is_surv;
    bool     coded;
    bool     has_local_name;
    uint32_t last_emit_ms;
    uint32_t last_seen_ms;
    char     name[33];
} ble_cache_entry_t;

static uint8_t                s_ext_scan_buf[BLE_GAP_SCAN_BUFFER_EXTENDED_MAX_SUPPORTED];
static ble_data_t             s_scan_data = { s_ext_scan_buf, sizeof(s_ext_scan_buf) };
static ble_gap_scan_params_t  s_scan_params;

static ble_raw_pkt_t          s_pkt_q[REPORT_Q_SIZE];
static volatile uint8_t       s_q_head;
static volatile uint8_t       s_q_tail;

static ble_cache_entry_t      s_cache[CACHE_SIZE];
static uint32_t               s_total_pkts;
static uint32_t               s_unique_devs;
static uint32_t               s_coded_pkts;
static uint32_t               s_ext_pkts;
static uint32_t               s_matter_devs;
static uint8_t                s_scan_mode; /* 1=DualPHY+Ext, 2=1M+Ext, 3=1M Legacy */
static uint32_t               s_tx_psel = 17;  /* P0.17 ("017" / D2)  */
static uint32_t               s_rx_psel = 6;   /* P0.06 ("006" / TXO) */
static bool                   s_uart_begun = false;

static void stop_hw_uart(void)
{
    if (s_uart_begun) {
        Serial1.end();
        s_uart_begun = false;
    }
}

static void start_hw_uart(uint32_t tx_psel, uint32_t rx_psel)
{
    stop_hw_uart();
    /* nRF52840 PS 6.34.2 requires TX pin configured as output=1 and RX as input
     * BEFORE UARTE PSEL + ENABLE are written. */
    nrf_gpio_pin_set(tx_psel);
    nrf_gpio_cfg_output(tx_psel);
    nrf_gpio_cfg_input(rx_psel, NRF_GPIO_PIN_PULLUP);

    Serial1.setPins(PRO_MICRO_RX_PIN, PRO_MICRO_TX_PIN);
    Serial1.begin(NRF_UART_BAUD);
    s_uart_begun = true;

    NRF_UARTE0->ENABLE   = UARTE_ENABLE_ENABLE_Disabled;
    NRF_UARTE0->PSEL.TXD = tx_psel;
    NRF_UARTE0->PSEL.RXD = rx_psel;
    NRF_UARTE0->ENABLE   = UARTE_ENABLE_ENABLE_Enabled;
    NRF_UARTE0->RXD.MAXCNT = 1;
    NRF_UARTE0->TASKS_STARTRX = 1;
}

static void run_tx_probe_sweep(void)
{
    static const uint32_t k_pins[] = {
        6, 8, 17, 20, 22, 24, 32, 11, 36, 38, 9, 10, 43, 45, 2, 29, 31
    };
    const size_t n_pins = sizeof(k_pins) / sizeof(k_pins[0]);

    for (size_t i = 0; i < n_pins; i++) {
        uint32_t psel = k_pins[i];
        char msg[48];
        snprintf(msg, sizeof(msg), "PROBING,P%u.%02u,PSEL=%lu\n",
                 (unsigned)(psel / 32U), (unsigned)(psel % 32U), (unsigned long)psel);
        if (Serial) {
            Serial.print(msg);
            Serial.flush();
        }

        stop_hw_uart();
        nrf_gpio_pin_clear(psel);
        nrf_gpio_cfg_output(psel);
        delay(25);
        nrf_gpio_pin_set(psel);
        delay(15);
        nrf_gpio_pin_clear(psel);
        delay(25);
        nrf_gpio_pin_set(psel);
        delay(15);

        Serial1.setPins(PRO_MICRO_RX_PIN, PRO_MICRO_TX_PIN);
        Serial1.begin(NRF_UART_BAUD);
        s_uart_begun = true;
        NRF_UARTE0->ENABLE   = UARTE_ENABLE_ENABLE_Disabled;
        NRF_UARTE0->PSEL.TXD = psel;
        NRF_UARTE0->PSEL.RXD = 0xFFFFFFFFUL;
        NRF_UARTE0->ENABLE   = UARTE_ENABLE_ENABLE_Enabled;

        for (int k = 0; k < 4; k++) {
            Serial1.print("HB,1,1,1,0,0,0\n");
            Serial1.flush();
            delay(20);
        }

        stop_hw_uart();
        nrf_gpio_cfg_input(psel, NRF_GPIO_PIN_NOPULL);
    }

    start_hw_uart(s_tx_psel, s_rx_psel);
    if (Serial) {
        Serial.print("PROBE,DONE\n");
        Serial.flush();
    }
}

static void uart_send_line(const char *line)
{
    if (!line || !*line) return;
    Serial1.print(line);
    if (Serial) {
        Serial.print(line);
    }
}

static void handle_cmd_line(const char *raw)
{
    char cmd[32];
    size_t j = 0;
    for (size_t i = 0; raw[i] != '\0' && j + 1 < sizeof(cmd); i++) {
        char c = raw[i];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') continue;
        if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
        cmd[j++] = c;
    }
    cmd[j] = '\0';
    if (cmd[0] == '\0') return;

    if (strcmp(cmd, "UF2") == 0 || strcmp(cmd, "BOOT") == 0) {
        uart_send_line("OK,UF2\n");
        Serial1.flush();
        if (Serial) Serial.flush();
        delay(60);
        enterUf2Dfu();
    } else if (strcmp(cmd, "DFU") == 0) {
        uart_send_line("OK,DFU\n");
        Serial1.flush();
        if (Serial) Serial.flush();
        delay(60);
        enterSerialDfu();
    } else if (strcmp(cmd, "RESET") == 0) {
        uart_send_line("OK,RESET\n");
        Serial1.flush();
        if (Serial) Serial.flush();
        delay(60);
        NVIC_SystemReset();
    } else if (strcmp(cmd, "PING") == 0) {
        char pong[80];
        snprintf(pong, sizeof(pong), "PONG,NRF52840,MODE=%u,PKTS=%lu,DEVS=%lu\n",
                 (unsigned)s_scan_mode,
                 (unsigned long)s_total_pkts,
                 (unsigned long)s_unique_devs);
        uart_send_line(pong);
    } else if (strcmp(cmd, "PROBE") == 0) {
        run_tx_probe_sweep();
    } else if (strncmp(cmd, "TXPIN=", 6) == 0) {
        uint32_t psel = (uint32_t)strtoul(cmd + 6, NULL, 10);
        s_tx_psel = psel;
        start_hw_uart(s_tx_psel, s_rx_psel);
        char ack[32];
        snprintf(ack, sizeof(ack), "OK,TXPIN=%lu\n", (unsigned long)s_tx_psel);
        uart_send_line(ack);
    }
}

static void poll_cmd_stream(Stream &s, char *buf, size_t *len, size_t cap)
{
    while (s.available() > 0) {
        int c = s.read();
        if (c < 0) break;
        if (c == '\r' || c == '\n') {
            if (*len > 0) {
                buf[*len] = '\0';
                handle_cmd_line(buf);
                *len = 0;
            }
        } else if (*len + 1 < cap) {
            buf[(*len)++] = (char)c;
        } else {
            *len = 0;
        }
    }
}

static bool start_max_ble_scan(void)
{
    /* Mode 1: Dual PHY (1M + Long-Range Coded), Extended 255B PDUs, Active scan.
     * Note: S140 requires interval >= 2 * window when both 1M & CODED are enabled. */
    memset(&s_scan_params, 0, sizeof(s_scan_params));
    s_scan_params.extended      = 1;
    s_scan_params.active        = 1;
    s_scan_params.filter_policy = BLE_GAP_SCAN_FP_ACCEPT_ALL;
    s_scan_params.scan_phys     = BLE_GAP_PHY_1MBPS | BLE_GAP_PHY_CODED;
    s_scan_params.interval      = 160; /* 100 ms (50 ms per PHY window -> 100% duty) */
    s_scan_params.window        = 80;  /* 50 ms per PHY */
    s_scan_params.timeout       = 0;

    uint32_t rc = sd_ble_gap_scan_start(&s_scan_params, &s_scan_data);
    if (rc == NRF_SUCCESS) {
        s_scan_mode = 1;
        return true;
    }

    /* Mode 2 Fallback: Extended 255B Active on 1M PHY continuous 100% duty */
    s_scan_params.extended  = 1;
    s_scan_params.scan_phys = BLE_GAP_PHY_1MBPS;
    s_scan_params.interval  = 80;
    s_scan_params.window    = 80;
    rc = sd_ble_gap_scan_start(&s_scan_params, &s_scan_data);
    if (rc == NRF_SUCCESS) {
        s_scan_mode = 2;
        return true;
    }

    /* Mode 3 Fallback: Legacy 1M Active continuous */
    s_scan_params.extended  = 0;
    s_scan_params.scan_phys = BLE_GAP_PHY_1MBPS;
    rc = sd_ble_gap_scan_start(&s_scan_params, &s_scan_data);
    if (rc == NRF_SUCCESS) {
        s_scan_mode = 3;
        return true;
    }

    s_scan_mode = 0;
    return false;
}

static void on_ble_event(ble_evt_t *evt)
{
    if (!evt) return;

    if (evt->header.evt_id == BLE_GAP_EVT_ADV_REPORT) {
        const ble_gap_evt_adv_report_t *rep = &evt->evt.gap_evt.params.adv_report;

        uint8_t next_head = (uint8_t)((s_q_head + 1U) % REPORT_Q_SIZE);
        if (next_head != s_q_tail) {
            ble_raw_pkt_t *slot = &s_pkt_q[s_q_head];
            for (int i = 0; i < 6; i++) {
                slot->addr[i] = rep->peer_addr.addr[5 - i];
            }
            slot->rssi          = rep->rssi;
            slot->primary_phy   = rep->primary_phy;
            slot->secondary_phy = rep->secondary_phy;
            slot->is_ext        = (rep->type.extended_pdu != 0);
            slot->is_scan_rsp   = (rep->type.scan_response != 0);

            uint16_t n = rep->data.len;
            if (n > sizeof(slot->data)) n = sizeof(slot->data);
            slot->len = (uint8_t)n;
            if (n > 0 && rep->data.p_data) {
                memcpy(slot->data, rep->data.p_data, n);
            }
            s_q_head = next_head;
        }

        if (rep->type.status != BLE_GAP_ADV_DATA_STATUS_INCOMPLETE_MORE_DATA) {
            uint32_t rc = sd_ble_gap_scan_start(NULL, &s_scan_data);
            if (rc == NRF_ERROR_INVALID_STATE) {
                sd_ble_gap_scan_start(&s_scan_params, &s_scan_data);
            }
        }
    } else if (evt->header.evt_id == BLE_GAP_EVT_TIMEOUT) {
        if (evt->evt.gap_evt.params.timeout.src == BLE_GAP_TIMEOUT_SRC_SCAN) {
            sd_ble_gap_scan_start(&s_scan_params, &s_scan_data);
        }
    }
}

static void sanitize_name(const char *in, size_t in_len, char *out, size_t out_sz)
{
    size_t o = 0;
    for (size_t i = 0; i < in_len && in[i] != '\0' && o + 1 < out_sz; i++) {
        uint8_t c = (uint8_t)in[i];
        if (c == ',' || c == '\r' || c == '\n' || c < 0x20 || c >= 0x7F) {
            out[o++] = ' ';
        } else {
            out[o++] = (char)c;
        }
    }
    while (o > 0 && out[o - 1] == ' ') o--;
    out[o] = '\0';
}

static const char *apple_continuity_label(const uint8_t *msd, uint8_t mlen)
{
    if (mlen < 3) return "Apple BLE";
    switch (msd[2]) {
    case 0x02: return "iBeacon";
    case 0x05: return "Apple AirDrop";
    case 0x07: return "Apple AirPods";
    case 0x09: return "Apple AirPlay";
    case 0x0C: return "Apple Handoff";
    case 0x10: return "Apple Nearby";
    case 0x12: return "Apple FindMy/AirTag";
    default:   return "Apple BLE";
    }
}

static const char *uuid16_fingerprint(uint16_t uuid)
{
    if (uuid >= 0x3100 && uuid <= 0x3500) {
        return "Flock Raven";
    }
    switch (uuid) {
    case 0xFFF6: return "Matter Node";
    case 0xFC81: return "Axon Bodycam";
    case 0xFE6B: return "Axon Signal";
    case 0xFE6C: return "Axon Signal";
    case 0x3080:
    case 0x3081:
    case 0x3082: return "Flipper Zero";
    case 0xFEED: return "Tile Tracker";
    case 0xFD5A: return "Samsung SmartTag";
    case 0xFD44: return "FindMy Tracker";
    case 0xFE2C: return "Google FastPair";
    case 0xFEAA: return "Eddystone";
    case 0xFE95: return "Xiaomi MiBeacon";
    case 0xFD6F: return "ExposureNotif";
    case 0xFD3D: return "SwitchBot";
    default:     return NULL;
    }
}

/* Match 128-bit BLE UUIDs (little-endian wire order):
 *  - Flock accessory GATT: e8ccbb38-9532-46a8-9fe5-1814df172e6f
 *  - Raven acoustic gunshot services: 00003100..000035FF-0000-1000-8000-00805f9b34fb
 *    (Bluetooth Base UUID tail + 16-bit short code in bytes [12..13], or zero-tail custom UUIDs) */
static const char *uuid128_fingerprint(const uint8_t u[16])
{
    static const uint8_t k_flock_uuid128[16] = {
        0x6F, 0x2E, 0x17, 0xDF, 0x14, 0x18, 0xE5, 0x9F,
        0xA8, 0x46, 0x32, 0x95, 0x38, 0xBB, 0xCC, 0xE8
    };
    static const uint8_t k_bt_base_tail[12] = {
        0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80, 0x00, 0x10, 0x00, 0x00
    };
    if (memcmp(u, k_flock_uuid128, 16) == 0) {
        return "Flock ALPR BLE";
    }
    uint16_t hi16 = (uint16_t)u[14] | ((uint16_t)u[15] << 8);
    uint16_t short16 = (uint16_t)u[12] | ((uint16_t)u[13] << 8);
    if (memcmp(u, k_bt_base_tail, 12) == 0 && hi16 == 0x0000) {
        return uuid16_fingerprint(short16);
    }
    /* Custom Raven 128-bit UUIDs carrying 000031xx..000035xx in the top 32 bits */
    if (hi16 == 0x0000 && short16 >= 0x3100 && short16 <= 0x35FF) {
        return "Flock Raven";
    }
    return NULL;
}

static const char *mfr_fingerprint(uint16_t cid)
{
    switch (cid) {
    case 0x0006: return "MS SwiftPair";
    case 0x0075: return "Samsung BLE";
    case 0x00E0: return "Google BLE";
    case 0x0059: return "Nordic BLE";
    case 0x02E5: return "Espressif BLE";
    case 0x0157: return "Huawei BLE";
    case 0x0087: return "Garmin BLE";
    case 0x0261: return "Axon Signal";
    case 0x034D: return "Axon Signal";
    case 0x09C8: return "Flock Penguin";
    default:     return NULL;
    }
}

static bool has_bytes_ci(const uint8_t *buf, uint8_t blen, const char *needle)
{
    size_t nlen = strlen(needle);
    if (nlen == 0 || blen < nlen) return false;
    for (uint8_t i = 0; i <= blen - nlen; i++) {
        size_t j = 0;
        while (j < nlen) {
            char a = (char)buf[i + j];
            char b = needle[j];
            if (a >= 'a' && a <= 'z') a = (char)(a - 'a' + 'A');
            if (b >= 'a' && b <= 'z') b = (char)(b - 'a' + 'A');
            if (a != b) break;
            j++;
        }
        if (j == nlen) return true;
    }
    return false;
}

static bool is_ten_digits(const char *s)
{
    if (!s || strlen(s) != 10) return false;
    for (int i = 0; i < 10; i++) {
        if (s[i] < '0' || s[i] > '9') return false;
    }
    return true;
}

static bool is_surv_label(const char *s)
{
    if (!s) return false;
    return strcmp(s, "Flock ALPR BLE") == 0 ||
           strcmp(s, "Flock Raven") == 0 ||
           strcmp(s, "Axon Signal") == 0 ||
           strcmp(s, "Axon Bodycam") == 0 ||
           strcmp(s, "Axon Fleet") == 0 ||
           strcmp(s, "Flock Penguin") == 0;
}

static void set_fallback(const char **fb, const char *cand)
{
    if (!cand) return;
    if (*fb == NULL || (is_surv_label(cand) && !is_surv_label(*fb))) {
        *fb = cand;
    }
}

static const char *payload_surv_hint(const uint8_t *buf, uint8_t len)
{
    if (!buf || len == 0) return NULL;
    if (has_bytes_ci(buf, len, "AXON FLEET")) return "Axon Fleet";
    if (has_bytes_ci(buf, len, "BWCDEVICE") ||
        has_bytes_ci(buf, len, "AXON") ||
        has_bytes_ci(buf, len, "TASER")) {
        return "Axon Bodycam";
    }
    if (has_bytes_ci(buf, len, "RAVEN")) return "Flock Raven";
    if (has_bytes_ci(buf, len, "FLOCK")) return "Flock ALPR BLE";
    return NULL;
}

static void parse_adv_payload(const uint8_t *data, uint8_t len,
                              bool *out_matter, bool *out_is_surv,
                              bool *out_has_local_name,
                              char *out_name, size_t out_sz)
{
    *out_matter = false;
    *out_is_surv = false;
    *out_has_local_name = false;
    out_name[0] = '\0';

    char local_name[33] = {0};
    bool have_complete_name = false;
    const char *fallback = NULL;

    uint16_t i = 0;
    while (i + 1 < len) {
        uint8_t flen = data[i];
        if (flen == 0 || i + 1 + flen > len) break;
        uint8_t type = data[i + 1];
        const uint8_t *val = &data[i + 2];
        uint8_t vlen = flen - 1;

        if ((type == 0x09 || type == 0x08) && vlen > 0) {
            if (type == 0x09 || !have_complete_name) {
                sanitize_name((const char *)val, vlen, local_name, sizeof(local_name));
                if (local_name[0]) {
                    if (is_ten_digits(local_name)) {
                        char rew[33];
                        snprintf(rew, sizeof(rew), "Penguin-%s", local_name);
                        snprintf(local_name, sizeof(local_name), "%s", rew);
                    }
                    *out_has_local_name = true;
                    if (type == 0x09) have_complete_name = true;
                }
            }
        } else if (type == 0x02 || type == 0x03) {
            for (uint8_t j = 0; j + 1 < vlen; j += 2) {
                if (val[j] == MATTER_UUID_LO && val[j + 1] == MATTER_UUID_HI) {
                    *out_matter = true;
                }
                uint16_t u16 = (uint16_t)val[j] | ((uint16_t)val[j + 1] << 8);
                set_fallback(&fallback, uuid16_fingerprint(u16));
            }
        } else if (type == 0x04 || type == 0x05) {
            /* 32-bit Service UUIDs (0x00003100..0x000035FF etc.) */
            for (uint8_t j = 0; j + 3 < vlen; j += 4) {
                uint16_t lo16 = (uint16_t)val[j] | ((uint16_t)val[j + 1] << 8);
                uint16_t hi16 = (uint16_t)val[j + 2] | ((uint16_t)val[j + 3] << 8);
                if (hi16 == 0x0000) {
                    set_fallback(&fallback, uuid16_fingerprint(lo16));
                }
            }
        } else if (type == 0x06 || type == 0x07) {
            for (uint8_t j = 0; j + 15 < vlen; j += 16) {
                set_fallback(&fallback, uuid128_fingerprint(&val[j]));
            }
        } else if (type == 0x20 && vlen >= 4) {
            /* Service Data - 32-bit UUID */
            uint16_t lo16 = (uint16_t)val[0] | ((uint16_t)val[1] << 8);
            uint16_t hi16 = (uint16_t)val[2] | ((uint16_t)val[3] << 8);
            if (hi16 == 0x0000) {
                set_fallback(&fallback, uuid16_fingerprint(lo16));
            }
        } else if (type == 0x21 && vlen >= 16) {
            set_fallback(&fallback, uuid128_fingerprint(val));
            if (vlen > 16) {
                set_fallback(&fallback, payload_surv_hint(val + 16, (uint8_t)(vlen - 16)));
            }
        } else if (type == 0x16 && vlen >= 2) {
            if (val[0] == MATTER_UUID_LO && val[1] == MATTER_UUID_HI) {
                *out_matter = true;
            }
            uint16_t u16 = (uint16_t)val[0] | ((uint16_t)val[1] << 8);
            set_fallback(&fallback, uuid16_fingerprint(u16));
            if (vlen > 2) {
                set_fallback(&fallback, payload_surv_hint(val + 2, (uint8_t)(vlen - 2)));
            }
        } else if (type == 0xFF && vlen >= 2) {
            uint16_t cid = (uint16_t)val[0] | ((uint16_t)val[1] << 8);
            if (cid == 0x004C) {
                set_fallback(&fallback, apple_continuity_label(val, vlen));
            } else {
                set_fallback(&fallback, mfr_fingerprint(cid));
                if (vlen > 2) {
                    set_fallback(&fallback, payload_surv_hint(val + 2, (uint8_t)(vlen - 2)));
                }
            }
        }

        i += (uint16_t)(1U + flen);
    }

    bool fb_is_surv = is_surv_label(fallback);
    bool name_is_surv = local_name[0] && (
        has_bytes_ci((const uint8_t *)local_name, (uint8_t)strlen(local_name), "flock") ||
        has_bytes_ci((const uint8_t *)local_name, (uint8_t)strlen(local_name), "raven") ||
        has_bytes_ci((const uint8_t *)local_name, (uint8_t)strlen(local_name), "axon") ||
        has_bytes_ci((const uint8_t *)local_name, (uint8_t)strlen(local_name), "penguin") ||
        has_bytes_ci((const uint8_t *)local_name, (uint8_t)strlen(local_name), "bwcdevice") ||
        has_bytes_ci((const uint8_t *)local_name, (uint8_t)strlen(local_name), "taser")
    );
    *out_is_surv = (fb_is_surv || name_is_surv);

    if (fb_is_surv && !name_is_surv) {
        snprintf(out_name, out_sz, "%s", fallback);
    } else if (*out_has_local_name && local_name[0]) {
        snprintf(out_name, out_sz, "%s", local_name);
    } else if (*out_matter) {
        snprintf(out_name, out_sz, "Matter Node");
    } else if (fallback) {
        snprintf(out_name, out_sz, "%s", fallback);
    }
}

static ble_cache_entry_t *cache_lookup_or_alloc(const uint8_t addr[6], uint32_t now_ms, bool *is_new)
{
    int free_idx = -1;
    int oldest_idx = 0;
    uint32_t oldest_ms = UINT32_MAX;

    for (int i = 0; i < CACHE_SIZE; i++) {
        if (s_cache[i].used) {
            if (memcmp(s_cache[i].addr, addr, 6) == 0) {
                *is_new = false;
                return &s_cache[i];
            }
            if (s_cache[i].last_seen_ms < oldest_ms) {
                oldest_ms = s_cache[i].last_seen_ms;
                oldest_idx = i;
            }
        } else if (free_idx < 0) {
            free_idx = i;
        }
    }

    int idx = (free_idx >= 0) ? free_idx : oldest_idx;
    memset(&s_cache[idx], 0, sizeof(s_cache[idx]));
    s_cache[idx].used = true;
    memcpy(s_cache[idx].addr, addr, 6);
    *is_new = true;
    return &s_cache[idx];
}

static void emit_ble_line(const ble_cache_entry_t *e)
{
    char final_name[33];
    if (e->coded && strncmp(e->name, "[LR] ", 5) != 0) {
        if (e->name[0]) snprintf(final_name, sizeof(final_name), "[LR] %s", e->name);
        else            snprintf(final_name, sizeof(final_name), "[LR] Coded PHY");
    } else {
        snprintf(final_name, sizeof(final_name), "%s", e->name);
    }

    char line[112];
    snprintf(line, sizeof(line), "B,%02X%02X%02X%02X%02X%02X,%d,%d,%s\n",
             e->addr[0], e->addr[1], e->addr[2], e->addr[3], e->addr[4], e->addr[5],
             (int)e->rssi, e->matter ? 1 : 0, final_name);
    uart_send_line(line);
}

static void process_pkt(const ble_raw_pkt_t *p)
{
    uint32_t now = millis();
    s_total_pkts++;
    bool coded = (p->primary_phy == BLE_GAP_PHY_CODED ||
                  p->secondary_phy == BLE_GAP_PHY_CODED);
    if (coded)     s_coded_pkts++;
    if (p->is_ext) s_ext_pkts++;

    bool matter = false;
    bool is_surv = false;
    bool has_local_name = false;
    char parsed_name[33] = {0};
    parse_adv_payload(p->data, p->len, &matter, &is_surv, &has_local_name, parsed_name, sizeof(parsed_name));

    bool is_new = false;
    ble_cache_entry_t *e = cache_lookup_or_alloc(p->addr, now, &is_new);

    bool upgraded = false;
    if (is_new) {
        s_unique_devs++;
        if (matter) s_matter_devs++;
        e->rssi = p->rssi;
        e->matter = matter;
        e->is_surv = is_surv;
        e->coded = coded;
        e->has_local_name = has_local_name;
        snprintf(e->name, sizeof(e->name), "%s", parsed_name);
        upgraded = true;
    } else {
        e->rssi = p->rssi;
        if (matter && !e->matter) {
            e->matter = true;
            s_matter_devs++;
            upgraded = true;
        }
        if (coded && !e->coded) {
            e->coded = true;
            upgraded = true;
        }
        if (is_surv && !e->is_surv && parsed_name[0]) {
            e->is_surv = true;
            if (has_local_name) e->has_local_name = true;
            snprintf(e->name, sizeof(e->name), "%s", parsed_name);
            upgraded = true;
        } else if (has_local_name && parsed_name[0] &&
                   (!e->is_surv || is_surv) &&
                   (!e->has_local_name || strcmp(e->name, parsed_name) != 0)) {
            e->has_local_name = true;
            snprintf(e->name, sizeof(e->name), "%s", parsed_name);
            upgraded = true;
        } else if (!e->name[0] && parsed_name[0]) {
            snprintf(e->name, sizeof(e->name), "%s", parsed_name);
            upgraded = true;
        }
    }
    e->last_seen_ms = now;

    if (upgraded || (now - e->last_emit_ms) >= REFRESH_MS) {
        e->last_emit_ms = now;
        emit_ble_line(e);
    }
}

void setup(void)
{
    pinMode(PRO_MICRO_LED_PIN, OUTPUT);
    digitalWrite(PRO_MICRO_LED_PIN, LOW);

    Serial.begin(115200);
    start_hw_uart(s_tx_psel, s_rx_psel);

    Bluefruit.autoConnLed(false);
    Bluefruit.begin(0, 1);
    Bluefruit.setTxPower(8);
    Bluefruit.setEventCallback(on_ble_event);

    start_max_ble_scan();

    char boot_hb[80];
    snprintf(boot_hb, sizeof(boot_hb), "HB,0,0,0,0,0,0\n");
    uart_send_line(boot_hb);
}

void loop(void)
{
    static uint32_t last_hb_ms = 0;
    static char usb_cmd_buf[32];
    static size_t usb_cmd_len = 0;
    static char uart_cmd_buf[32];
    static size_t uart_cmd_len = 0;

    if (Serial) {
        poll_cmd_stream(Serial, usb_cmd_buf, &usb_cmd_len, sizeof(usb_cmd_buf));
    }
    poll_cmd_stream(Serial1, uart_cmd_buf, &uart_cmd_len, sizeof(uart_cmd_buf));

    while (s_q_tail != s_q_head) {
        ble_raw_pkt_t pkt = s_pkt_q[s_q_tail];
        s_q_tail = (uint8_t)((s_q_tail + 1U) % REPORT_Q_SIZE);
        process_pkt(&pkt);
    }

    uint32_t now = millis();
    if ((now - last_hb_ms) >= HB_INTERVAL_MS) {
        last_hb_ms = now;
        digitalWrite(PRO_MICRO_LED_PIN, HIGH);

        char hb[96];
        snprintf(hb, sizeof(hb), "HB,%lu,%lu,%lu,%lu,%lu,%lu\n",
                 (unsigned long)(now / 1000UL),
                 (unsigned long)s_total_pkts,
                 (unsigned long)s_unique_devs,
                 (unsigned long)s_coded_pkts,
                 (unsigned long)s_ext_pkts,
                 (unsigned long)s_matter_devs);
        uart_send_line(hb);

        delay(15);
        digitalWrite(PRO_MICRO_LED_PIN, LOW);
    }

    delay(4);
}
