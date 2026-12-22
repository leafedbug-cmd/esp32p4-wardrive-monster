#include "eth_tools.h"

#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "alpr_db.h"
#include "board_config.h"
#include "driver/gpio.h"
#include "esp_eth.h"
#include "esp_eth_mac_esp.h"
#include "esp_eth_netif_glue.h"
#include "esp_eth_phy.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lwip/etharp.h"
#include "lwip/inet.h"
#include "lwip/ip4_addr.h"
#include "lwip/sockets.h"
#include "lwip/tcpip.h"
#include "node_fleet.h"
#include "oui.h"
#include "ping/ping_sock.h"
#include "rf_intel.h"
#include "sdcard.h"
#include "wardrive.h"

static const char *TAG = "eth_tools";

#define ETH_PHY_RST_GPIO GPIO_NUM_51
#define ETH_SCAN_CSV     SD_MOUNT_POINT "/eth_scan.csv"

static SemaphoreHandle_t  s_lock;
static esp_eth_handle_t   s_eth_handle;
static esp_netif_t       *s_eth_netif;
static httpd_handle_t     s_httpd;
static eth_status_t       s_st;
static uint32_t           s_gw_ip_be;
static uint32_t           s_own_ip_be;
static uint32_t           s_mask_be;

static bool lock(void)   { return s_lock && xSemaphoreTake(s_lock, portMAX_DELAY) == pdTRUE; }
static void unlock(void) { if (s_lock) xSemaphoreGive(s_lock); }

static void eth_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base;
    esp_eth_handle_t h = *(esp_eth_handle_t *)data;
    if (!lock()) return;
    switch (id) {
    case ETHERNET_EVENT_CONNECTED: {
        eth_speed_t sp = ETH_SPEED_10M;
        eth_duplex_t dp = ETH_DUPLEX_HALF;
        esp_eth_ioctl(h, ETH_CMD_G_SPEED, &sp);
        esp_eth_ioctl(h, ETH_CMD_G_DUPLEX_MODE, &dp);
        esp_eth_ioctl(h, ETH_CMD_G_MAC_ADDR, s_st.mac);
        s_st.link_up = true;
        s_st.speed_mbps = (sp == ETH_SPEED_100M) ? 100 : 10;
        s_st.full_duplex = (dp == ETH_DUPLEX_FULL);
        ESP_LOGI(TAG, "ETH link UP: %uM %s",
                 (unsigned)s_st.speed_mbps, s_st.full_duplex ? "FD" : "HD");
        break;
    }
    case ETHERNET_EVENT_DISCONNECTED:
        s_st.link_up = false;
        s_st.has_ip = false;
        s_st.speed_mbps = 0;
        s_st.ip[0] = s_st.gw[0] = s_st.mask[0] = '\0';
        s_gw_ip_be = s_own_ip_be = s_mask_be = 0;
        ESP_LOGI(TAG, "ETH link DOWN");
        break;
    case ETHERNET_EVENT_START:
        esp_eth_ioctl(h, ETH_CMD_G_MAC_ADDR, s_st.mac);
        break;
    default:
        break;
    }
    unlock();
}

static void ip_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg; (void)base;
    if (!lock()) return;
    if (id == IP_EVENT_ETH_GOT_IP) {
        const ip_event_got_ip_t *ev = (const ip_event_got_ip_t *)data;
        s_st.has_ip = true;
        s_own_ip_be = ev->ip_info.ip.addr;
        s_gw_ip_be  = ev->ip_info.gw.addr;
        s_mask_be   = ev->ip_info.netmask.addr;
        snprintf(s_st.ip, sizeof(s_st.ip), IPSTR, IP2STR(&ev->ip_info.ip));
        snprintf(s_st.gw, sizeof(s_st.gw), IPSTR, IP2STR(&ev->ip_info.gw));
        snprintf(s_st.mask, sizeof(s_st.mask), IPSTR, IP2STR(&ev->ip_info.netmask));
        ESP_LOGI(TAG, "ETH GOT IP: %s gw=%s mask=%s", s_st.ip, s_st.gw, s_st.mask);
    } else if (id == IP_EVENT_ETH_LOST_IP) {
        s_st.has_ip = false;
        s_st.ip[0] = s_st.gw[0] = s_st.mask[0] = '\0';
        s_gw_ip_be = s_own_ip_be = s_mask_be = 0;
        ESP_LOGI(TAG, "ETH LOST IP");
    }
    unlock();
}

esp_err_t eth_tools_start(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_lock) return ESP_ERR_NO_MEM;

    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    s_eth_netif = esp_netif_new(&netif_cfg);
    if (!s_eth_netif) return ESP_FAIL;

    eth_mac_config_t mac_cfg = ETH_MAC_DEFAULT_CONFIG();
    eth_esp32_emac_config_t emac_cfg = ETH_ESP32_EMAC_DEFAULT_CONFIG();
    esp_eth_mac_t *mac = esp_eth_mac_new_esp32(&emac_cfg, &mac_cfg);
    if (!mac) {
        ESP_LOGW(TAG, "EMAC init failed");
        return ESP_FAIL;
    }

    eth_phy_config_t phy_cfg = ETH_PHY_DEFAULT_CONFIG();
    phy_cfg.phy_addr = -1; /* auto-detect IP101 addr 0 or 1 */
    phy_cfg.reset_gpio_num = ETH_PHY_RST_GPIO;
    esp_eth_phy_t *phy = esp_eth_phy_new_ip101(&phy_cfg);
    if (!phy) {
        ESP_LOGW(TAG, "IP101 PHY alloc failed");
        return ESP_FAIL;
    }

    esp_eth_config_t eth_cfg = ETH_DEFAULT_CONFIG(mac, phy);
    esp_err_t err = esp_eth_driver_install(&eth_cfg, &s_eth_handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "IP101 auto-addr failed (%s); retrying phy_addr=1", esp_err_to_name(err));
        phy_cfg.phy_addr = 1;
        phy = esp_eth_phy_new_ip101(&phy_cfg);
        if (!phy) return ESP_FAIL;
        esp_eth_config_t retry_cfg = ETH_DEFAULT_CONFIG(mac, phy);
        err = esp_eth_driver_install(&retry_cfg, &s_eth_handle);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "ETH driver install failed: %s", esp_err_to_name(err));
            return err;
        }
    }

    esp_netif_attach(s_eth_netif, esp_eth_new_netif_glue(s_eth_handle));
    esp_event_handler_register(ETH_EVENT, ESP_EVENT_ANY_ID, &eth_event_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, &ip_event_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_LOST_IP, &ip_event_handler, NULL);

    err = esp_eth_start(s_eth_handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "esp_eth_start failed: %s", esp_err_to_name(err));
        return err;
    }

    if (lock()) {
        s_st.inited = true;
        snprintf(s_st.ping_summary, sizeof(s_st.ping_summary), "NO PING YET");
        unlock();
    }
    ESP_LOGI(TAG, "ETH IP101 ready (RMII MDC=31 MDIO=52 RST=51)");
    return ESP_OK;
}

void eth_tools_get_status(eth_status_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (lock()) {
        *out = s_st;
        unlock();
    }
}

/* ---- Async Gateway Ping ---- */

typedef struct {
    SemaphoreHandle_t done;
    uint32_t          rx;
    uint32_t          tx;
    uint32_t          total_ms;
} ping_ctx_t;

static void on_ping_success(esp_ping_handle_t hdl, void *args)
{
    ping_ctx_t *c = (ping_ctx_t *)args;
    uint32_t elapsed = 0;
    esp_ping_get_profile(hdl, ESP_PING_PROF_TIMEGAP, &elapsed, sizeof(elapsed));
    c->rx++;
    c->total_ms += elapsed;
}

static void on_ping_end(esp_ping_handle_t hdl, void *args)
{
    ping_ctx_t *c = (ping_ctx_t *)args;
    esp_ping_get_profile(hdl, ESP_PING_PROF_REQUEST, &c->tx, sizeof(c->tx));
    if (c->done) xSemaphoreGive(c->done);
}

static void ping_task(void *arg)
{
    (void)arg;
    uint32_t gw_be = 0;
    if (lock()) {
        gw_be = s_gw_ip_be;
        unlock();
    }
    if (gw_be == 0) {
        if (lock()) {
            snprintf(s_st.ping_summary, sizeof(s_st.ping_summary), "GW NO IP");
            s_st.ping_running = false;
            unlock();
        }
        vTaskDelete(NULL);
        return;
    }

    ping_ctx_t ctx = { .done = xSemaphoreCreateBinary() };
    esp_ping_config_t cfg = ESP_PING_DEFAULT_CONFIG();
    cfg.target_addr.type = IPADDR_TYPE_V4;
    cfg.target_addr.u_addr.ip4.addr = gw_be;
    cfg.count = 4;
    cfg.interval_ms = 200;
    cfg.timeout_ms = 1000;

    esp_ping_callbacks_t cbs = {
        .on_ping_success = on_ping_success,
        .on_ping_end     = on_ping_end,
        .cb_args         = &ctx,
    };
    esp_ping_handle_t ping = NULL;
    if (esp_ping_new_session(&cfg, &cbs, &ping) == ESP_OK && ping) {
        esp_ping_start(ping);
        xSemaphoreTake(ctx.done, pdMS_TO_TICKS(6000));
        esp_ping_stop(ping);
        esp_ping_delete_session(ping);
    }
    if (ctx.done) vSemaphoreDelete(ctx.done);

    if (lock()) {
        if (ctx.rx > 0) {
            snprintf(s_st.ping_summary, sizeof(s_st.ping_summary),
                     "GW %lu/%lu avg %lums",
                     (unsigned long)ctx.rx,
                     (unsigned long)(ctx.tx ? ctx.tx : 4),
                     (unsigned long)(ctx.total_ms / ctx.rx));
        } else {
            snprintf(s_st.ping_summary, sizeof(s_st.ping_summary), "GW TIMEOUT (0/4)");
        }
        s_st.ping_running = false;
        unlock();
    }
    vTaskDelete(NULL);
}

void eth_tools_trigger_ping_gw(void)
{
    if (!lock()) return;
    if (!s_st.has_ip || s_st.ping_running) {
        unlock();
        return;
    }
    s_st.ping_running = true;
    snprintf(s_st.ping_summary, sizeof(s_st.ping_summary), "PINGING GW...");
    unlock();
    xTaskCreatePinnedToCore(ping_task, "eth_ping", 4096, NULL, 3, NULL, 0);
}

/* ---- Async LAN ARP Sweep ---- */

static void save_eth_scan_csv(const eth_host_t *hosts, uint8_t count)
{
    if (!sdcard_mounted()) return;
    FILE *f = fopen(ETH_SCAN_CSV, "w");
    if (!f) return;
    fprintf(f, "IP,MAC,Vendor\n");
    for (uint8_t i = 0; i < count; i++) {
        uint32_t ip = hosts[i].ip_be;
        const uint8_t *b = (const uint8_t *)&ip;
        const uint8_t *m = hosts[i].mac;
        fprintf(f, "%u.%u.%u.%u,%02X:%02X:%02X:%02X:%02X:%02X,%s\n",
                b[0], b[1], b[2], b[3],
                m[0], m[1], m[2], m[3], m[4], m[5],
                hosts[i].vendor ? hosts[i].vendor : "Unknown");
    }
    fflush(f);
    fsync(fileno(f));
    fclose(f);
    ESP_LOGI(TAG, "saved %s (%u hosts)", ETH_SCAN_CSV, (unsigned)count);
}

static void lan_scan_task(void *arg)
{
    (void)arg;
    uint32_t own_be = 0;
    if (lock()) {
        own_be = s_own_ip_be;
        unlock();
    }
    if (own_be == 0) {
        if (lock()) { s_st.scan_running = false; unlock(); }
        vTaskDelete(NULL);
        return;
    }

    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock >= 0) {
        uint32_t base = own_be & 0x00FFFFFFU; /* /24 in network LE order */
        uint8_t payload = 0;
        for (uint32_t host = 1; host <= 254; host++) {
            uint32_t dst_be = base | (host << 24);
            if (dst_be == own_be) continue;
            struct sockaddr_in addr = {
                .sin_family = AF_INET,
                .sin_port = htons(9),
                .sin_addr.s_addr = dst_be,
            };
            sendto(sock, &payload, 1, 0, (struct sockaddr *)&addr, sizeof(addr));
            vTaskDelay(pdMS_TO_TICKS(4));
        }
        close(sock);
    }

    vTaskDelay(pdMS_TO_TICKS(250));

    eth_host_t found[ETH_MAX_HOSTS];
    memset(found, 0, sizeof(found));
    uint8_t n = 0;

    LOCK_TCPIP_CORE();
    for (size_t i = 0; i < ARP_TABLE_SIZE && n < ETH_MAX_HOSTS; i++) {
        ip4_addr_t *ip = NULL;
        struct netif *netif = NULL;
        struct eth_addr *eth = NULL;
        if (etharp_get_entry(i, &ip, &netif, &eth) == 1 && ip && eth) {
            if ((ip->addr & 0x00FFFFFFU) != (own_be & 0x00FFFFFFU)) continue;
            found[n].ip_be = ip->addr;
            memcpy(found[n].mac, eth->addr, 6);
            found[n].vendor = oui_lookup(found[n].mac, NULL);
            n++;
        }
    }
    UNLOCK_TCPIP_CORE();

    save_eth_scan_csv(found, n);

    if (lock()) {
        memcpy(s_st.hosts, found, sizeof(found));
        s_st.host_count = n;
        s_st.scan_running = false;
        unlock();
    }
    ESP_LOGI(TAG, "LAN scan done: %u hosts", (unsigned)n);
    vTaskDelete(NULL);
}

void eth_tools_trigger_lan_scan(void)
{
    if (!lock()) return;
    if (!s_st.has_ip || s_st.scan_running) {
        unlock();
        return;
    }
    s_st.scan_running = true;
    unlock();
    xTaskCreatePinnedToCore(lan_scan_task, "eth_scan", 4096, NULL, 3, NULL, 0);
}

/* ---- Lightweight SD Card File & Status HTTP Server ---- */

static esp_err_t http_status_cb(httpd_req_t *req)
{
    wardrive_stats_t ws = wardrive_get_stats();
    rf_summary_t sum;
    rf_intel_get_summary(&sum);
    eth_status_t es;
    eth_tools_get_status(&es);
    node_hub_status_t hub;
    node_info_t n1;
    node_fleet_get_hub(&hub);
    node_fleet_get_node(1, &n1);

    char json[448];
    snprintf(json, sizeof(json),
             "{\"wifi_live\":%lu,\"wifi_5g_live\":%lu,\"ble_live\":%lu,"
             "\"total_logged\":%lu,\"gps_fix\":%s,"
             "\"alpr_pois\":%lu,\"eth_ip\":\"%s\",\"sd_free_mb\":%lu,"
             "\"c6_hub_mode\":%s,\"node1_online\":%s,\"node1_rssi\":%d,\"node1_obs\":%lu}",
             (unsigned long)sum.live_wifi, (unsigned long)sum.live_wifi_5g,
             (unsigned long)sum.live_ble,
             (unsigned long)(ws.wifi_unique + ws.ble_unique + ws.zigbee_unique),
             wardrive_has_fix() ? "true" : "false",
             (unsigned long)alpr_db_count(),
             es.ip,
             (unsigned long)sdcard_free_mb(),
             hub.hub_mode ? "true" : "false",
             n1.online ? "true" : "false",
             (int)n1.link_rssi,
             (unsigned long)n1.rx_obs);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t http_index_cb(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_sendstr_chunk(req,
        "<!doctype html><html><head><meta charset='utf-8'>"
        "<title>Wardrive Monster SD</title>"
        "<style>body{background:#04070c;color:#e2f5ff;font-family:monospace;padding:16px}"
        "a{color:#00e5ff}table{border-collapse:collapse;margin-top:12px}"
        "td,th{border:1px solid #18283a;padding:6px 10px;text-align:left}</style></head>"
        "<body><h2>ESP32-P4 Wardrive Monster</h2>"
        "<p><a href='/status'>/status (JSON)</a></p>"
        "<table><tr><th>File</th><th>Size</th></tr>");

    if (sdcard_mounted()) {
        DIR *dir = opendir(SD_MOUNT_POINT);
        if (dir) {
            struct dirent *ent;
            char path[320];
            char row[640];
            while ((ent = readdir(dir)) != NULL) {
                if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) continue;
                snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, ent->d_name);
                struct stat st;
                unsigned long sz = (stat(path, &st) == 0) ? (unsigned long)st.st_size : 0;
                snprintf(row, sizeof(row),
                         "<tr><td><a href='/dl/%s'>%s</a></td><td>%lu</td></tr>",
                         ent->d_name, ent->d_name, sz);
                httpd_resp_sendstr_chunk(req, row);
            }
            closedir(dir);
        }
    } else {
        httpd_resp_sendstr_chunk(req, "<tr><td colspan='2'>SD not mounted</td></tr>");
    }

    httpd_resp_sendstr_chunk(req, "</table></body></html>");
    return httpd_resp_sendstr_chunk(req, NULL);
}

static esp_err_t http_dl_cb(httpd_req_t *req)
{
    if (!sdcard_mounted()) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "SD not mounted");
        return ESP_FAIL;
    }
    const char *fname = req->uri + 4; /* strip "/dl/" */
    if (!fname[0] || strchr(fname, '/') || strchr(fname, '\\') || strstr(fname, "..")) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Bad filename");
        return ESP_FAIL;
    }

    char path[160];
    snprintf(path, sizeof(path), "%s/%s", SD_MOUNT_POINT, fname);
    FILE *f = fopen(path, "rb");
    if (!f) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Not found");
        return ESP_FAIL;
    }

    char *buf = malloc(4096);
    if (!buf) {
        fclose(f);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/octet-stream");
    char disp[160];
    snprintf(disp, sizeof(disp), "attachment; filename=\"%s\"", fname);
    httpd_resp_set_hdr(req, "Content-Disposition", disp);

    size_t got;
    while ((got = fread(buf, 1, 4096, f)) > 0) {
        if (httpd_resp_send_chunk(req, buf, (ssize_t)got) != ESP_OK) {
            free(buf);
            fclose(f);
            return ESP_FAIL;
        }
    }
    free(buf);
    fclose(f);
    return httpd_resp_send_chunk(req, NULL, 0);
}

esp_err_t eth_tools_set_http(bool enable)
{
    if (!lock()) return ESP_FAIL;
    if (enable && s_httpd) { unlock(); return ESP_OK; }
    if (!enable && !s_httpd) { unlock(); return ESP_OK; }

    if (enable) {
        httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
        cfg.uri_match_fn = httpd_uri_match_wildcard;
        cfg.stack_size = 6144;
        esp_err_t err = httpd_start(&s_httpd, &cfg);
        if (err == ESP_OK) {
            static const httpd_uri_t u_root = {
                .uri = "/", .method = HTTP_GET, .handler = http_index_cb
            };
            static const httpd_uri_t u_stat = {
                .uri = "/status", .method = HTTP_GET, .handler = http_status_cb
            };
            static const httpd_uri_t u_dl = {
                .uri = "/dl/*", .method = HTTP_GET, .handler = http_dl_cb
            };
            httpd_register_uri_handler(s_httpd, &u_root);
            httpd_register_uri_handler(s_httpd, &u_stat);
            httpd_register_uri_handler(s_httpd, &u_dl);
            s_st.http_running = true;
            ESP_LOGI(TAG, "HTTP file server started on port 80");
        } else {
            s_httpd = NULL;
            s_st.http_running = false;
            ESP_LOGW(TAG, "httpd_start failed: %s", esp_err_to_name(err));
        }
        unlock();
        return err;
    } else {
        httpd_stop(s_httpd);
        s_httpd = NULL;
        s_st.http_running = false;
        ESP_LOGI(TAG, "HTTP file server stopped");
        unlock();
        return ESP_OK;
    }
}
