#pragma once

/*
 * node_proto.h — Shared ESP-NOW air protocol and C6<->P4 SDIO stream protocol
 * for the ESP32-P4 Wardrive Monster multi-node architecture.
 *
 * Pure C99: depends only on <stdint.h>, <stdbool.h>, <string.h>.
 * All multi-byte integers are explicitly encoded little-endian; no struct ABI
 * or compiler padding assumptions cross the air or SDIO wire.
 *
 * Topology:
 *   source_id = 0      P4 local base rig (wired P4 + C6 + C5 + nRF52840)
 *   source_id = 1..8   External wireless nodes (Node 1 = Lonely Binary WROOM-32UE)
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Common constants --------------------------------------------------- */

#define WN_ESPNOW_CHANNEL     1U
#define WN_ESPNOW_CHANNEL_5G  149U
#define WN_MAX_NODES          8U

#define WN_OBS_WIFI           0U
#define WN_OBS_BLE            1U

#define WN_OBS_FLAG_HIDDEN    (1U << 0)

/* ---- ESP-NOW air protocol (<= 240 B, fits ESP-NOW v1 250 B limit) ------- */

#define WN_AIR_MAGIC0         0x57U  /* 'W' */
#define WN_AIR_MAGIC1         0x4EU  /* 'N' */
#define WN_AIR_VER            1U

#define WN_PKT_HUB_BEACON     0x01U  /* C6 Hub -> Node(s), 20 B */
#define WN_PKT_NODE_BATCH     0x02U  /* Node -> C6 Hub, 16 + count*44 + 4 B */
#define WN_PKT_NODE_HB        0x03U  /* Node -> C6 Hub, 42 B */

#define WN_AIR_BEACON_SIZE    20U
#define WN_AIR_BATCH_HDR_SIZE 16U
#define WN_AIR_OBS_SIZE       44U
#define WN_AIR_BATCH_MAX      5U
#define WN_AIR_HB_SIZE        42U
#define WN_AIR_CRC_SIZE       4U
#define WN_AIR_MAX_SIZE       (WN_AIR_BATCH_HDR_SIZE + (WN_AIR_BATCH_MAX * WN_AIR_OBS_SIZE) + WN_AIR_CRC_SIZE)

/* ---- C6 Hub <-> P4 SDIO stream protocol (0xA5 0x5A, ver=1) -------------- */

#define C6_MAGIC0             0xA5U
#define C6_MAGIC1             0x5AU
#define C6_PROTO_VER          1U
#define C6_HDR_LEN            10U
#define C6_CRC_LEN            4U
#define C6_MAX_PAYLOAD        512U

/* Legacy sensor message types kept for backward compatibility */
#define C6_MSG_LEGACY_AP      0x01U
#define C6_MSG_LEGACY_HB      0x03U

/* C6 Hub -> P4 message types */
#define C6_MSG_HUB_HB         0x10U  /* 24 B payload */
#define C6_MSG_NODE_OBS       0x11U  /* 48 B payload */
#define C6_MSG_NODE_HB        0x12U  /* 36 B payload */

/* P4 -> C6 Hub OTA command types & reply */
#define C6_CMD_OTA_BEGIN      0x20U  /* 4 B payload: total_bytes */
#define C6_CMD_OTA_CHUNK      0x21U  /* 4 + N B payload: offset + data[1..384] */
#define C6_CMD_OTA_END        0x22U  /* 8 B payload: total_bytes + image_crc32 */
#define C6_MSG_OTA_ACK        0x23U  /* 8 B payload: cmd, status, reserved, offset */

#define C6_HUB_HB_PLEN        24U
#define C6_NODE_OBS_PLEN      48U
#define C6_NODE_HB_PLEN       36U
#define C6_OTA_BEGIN_PLEN     4U
#define C6_OTA_CHUNK_MAX      384U
#define C6_OTA_END_PLEN       8U
#define C6_OTA_ACK_PLEN       8U

/* ---- Decoded structs ---------------------------------------------------- */

typedef struct {
    uint8_t  kind;       /* WN_OBS_WIFI / WN_OBS_BLE */
    uint8_t  auth;
    uint8_t  channel;
    int8_t   rssi;
    uint8_t  obs_flags;
    uint8_t  addr[6];    /* MSB-first */
    uint8_t  name_len;   /* 0..32 */
    char     name[33];   /* NUL-terminated locally */
} wn_obs_item_t;

typedef struct {
    uint8_t  hub_channel;
    uint8_t  active_nodes_mask;
    uint8_t  flags;
    uint32_t hub_uptime_s;
    uint32_t hub_rx_pkts;
} wn_hub_beacon_t;

typedef struct {
    uint8_t       node_id;
    uint8_t       count;
    uint16_t      seq;
    uint32_t      uptime_s;
    uint8_t       node_flags;
    wn_obs_item_t items[WN_AIR_BATCH_MAX];
} wn_node_batch_t;

typedef struct {
    uint8_t  node_id;
    uint8_t  cur_ch;
    uint16_t seq;
    uint32_t uptime_s;
    uint32_t wifi_aps;
    uint32_t ble_devs;
    uint32_t sweeps;
    uint32_t tx_pkts;
    uint32_t drops;
    uint8_t  node_mac[6];
} wn_node_hb_t;

typedef struct {
    uint32_t uptime_s;
    uint32_t espnow_rx_pkts;
    uint32_t obs_forwarded;
    uint32_t sdio_drops;
    uint8_t  hub_mac[6];
    uint8_t  hub_channel;
    uint8_t  active_nodes_mask;
} c6_hub_hb_t;

typedef struct {
    uint8_t  node_id;
    int8_t   link_rssi;
    uint8_t  kind;
    uint8_t  auth;
    uint8_t  channel;
    int8_t   obs_rssi;
    uint8_t  obs_flags;
    uint8_t  name_len;
    uint8_t  addr[6];
    char     name[33];
} c6_node_obs_t;

typedef struct {
    uint8_t  node_id;
    int8_t   link_rssi;
    uint8_t  cur_ch;
    uint8_t  node_flags;
    uint32_t uptime_s;
    uint32_t wifi_aps;
    uint32_t ble_devs;
    uint32_t sweeps;
    uint32_t tx_pkts;
    uint32_t drops;
    uint8_t  node_mac[6];
} c6_node_hb_t;

typedef struct {
    uint8_t  cmd;
    int8_t   status;
    uint32_t offset;
} c6_ota_ack_t;

/* ---- Little-endian & CRC32 helpers -------------------------------------- */

static inline uint16_t wn_get_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t wn_get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static inline void wn_put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
}

static inline void wn_put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8) & 0xFFU);
    p[2] = (uint8_t)((v >> 16) & 0xFFU);
    p[3] = (uint8_t)((v >> 24) & 0xFFU);
}

static inline uint32_t wn_crc32_update(uint32_t crc, const uint8_t *p, size_t n)
{
    while (n--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++) {
            crc = (crc >> 1) ^ ((0U - (crc & 1U)) & 0xEDB88320U);
        }
    }
    return crc;
}

static inline uint32_t wn_crc32(const uint8_t *p, size_t n)
{
    return ~wn_crc32_update(0xFFFFFFFFU, p, n);
}

/* ---- ESP-NOW air encode/decode ------------------------------------------ */

static inline size_t wn_air_encode_beacon(uint8_t out[WN_AIR_BEACON_SIZE],
                                          const wn_hub_beacon_t *b)
{
    memset(out, 0, WN_AIR_BEACON_SIZE);
    out[0] = WN_AIR_MAGIC0;
    out[1] = WN_AIR_MAGIC1;
    out[2] = WN_AIR_VER;
    out[3] = WN_PKT_HUB_BEACON;
    out[4] = b->hub_channel;
    out[5] = b->active_nodes_mask;
    out[6] = b->flags;
    out[7] = 0;
    wn_put_u32(out + 8, b->hub_uptime_s);
    wn_put_u32(out + 12, b->hub_rx_pkts);
    wn_put_u32(out + 16, wn_crc32(out, 16));
    return WN_AIR_BEACON_SIZE;
}

static inline bool wn_air_decode_beacon(const uint8_t *buf, size_t len,
                                        wn_hub_beacon_t *b)
{
    if (!buf || !b || len < WN_AIR_BEACON_SIZE) return false;
    if (buf[0] != WN_AIR_MAGIC0 || buf[1] != WN_AIR_MAGIC1 ||
        buf[2] != WN_AIR_VER || buf[3] != WN_PKT_HUB_BEACON) return false;
    if (wn_get_u32(buf + 16) != wn_crc32(buf, 16)) return false;
    b->hub_channel       = buf[4];
    b->active_nodes_mask = buf[5];
    b->flags             = buf[6];
    b->hub_uptime_s      = wn_get_u32(buf + 8);
    b->hub_rx_pkts       = wn_get_u32(buf + 12);
    return true;
}

static inline size_t wn_air_encode_batch(uint8_t out[WN_AIR_MAX_SIZE],
                                         const wn_node_batch_t *batch)
{
    uint8_t cnt = batch->count;
    if (cnt == 0 || cnt > WN_AIR_BATCH_MAX) return 0;

    memset(out, 0, WN_AIR_BATCH_HDR_SIZE);
    out[0] = WN_AIR_MAGIC0;
    out[1] = WN_AIR_MAGIC1;
    out[2] = WN_AIR_VER;
    out[3] = WN_PKT_NODE_BATCH;
    out[4] = batch->node_id;
    out[5] = cnt;
    wn_put_u16(out + 6, batch->seq);
    wn_put_u32(out + 8, batch->uptime_s);
    out[12] = batch->node_flags;

    size_t off = WN_AIR_BATCH_HDR_SIZE;
    for (uint8_t i = 0; i < cnt; i++) {
        const wn_obs_item_t *it = &batch->items[i];
        uint8_t *dst = out + off;
        memset(dst, 0, WN_AIR_OBS_SIZE);
        uint8_t nlen = it->name_len > 32U ? 32U : it->name_len;
        dst[0] = it->kind;
        dst[1] = it->auth;
        dst[2] = it->channel;
        dst[3] = (uint8_t)it->rssi;
        dst[4] = it->obs_flags;
        memcpy(dst + 5, it->addr, 6);
        dst[11] = nlen;
        if (nlen > 0) memcpy(dst + 12, it->name, nlen);
        off += WN_AIR_OBS_SIZE;
    }

    wn_put_u32(out + off, wn_crc32(out, off));
    return off + WN_AIR_CRC_SIZE;
}

static inline bool wn_air_decode_batch(const uint8_t *buf, size_t len,
                                       wn_node_batch_t *batch)
{
    if (!buf || !batch || len < WN_AIR_BATCH_HDR_SIZE + WN_AIR_CRC_SIZE) return false;
    if (buf[0] != WN_AIR_MAGIC0 || buf[1] != WN_AIR_MAGIC1 ||
        buf[2] != WN_AIR_VER || buf[3] != WN_PKT_NODE_BATCH) return false;
    uint8_t cnt = buf[5];
    if (cnt == 0 || cnt > WN_AIR_BATCH_MAX) return false;
    size_t body = WN_AIR_BATCH_HDR_SIZE + (size_t)cnt * WN_AIR_OBS_SIZE;
    if (len < body + WN_AIR_CRC_SIZE) return false;
    if (wn_get_u32(buf + body) != wn_crc32(buf, body)) return false;

    memset(batch, 0, sizeof(*batch));
    batch->node_id    = buf[4];
    batch->count      = cnt;
    batch->seq        = wn_get_u16(buf + 6);
    batch->uptime_s   = wn_get_u32(buf + 8);
    batch->node_flags = buf[12];

    size_t off = WN_AIR_BATCH_HDR_SIZE;
    for (uint8_t i = 0; i < cnt; i++) {
        const uint8_t *src = buf + off;
        wn_obs_item_t *it = &batch->items[i];
        it->kind      = src[0];
        it->auth      = src[1];
        it->channel   = src[2];
        it->rssi      = (int8_t)src[3];
        it->obs_flags = src[4];
        memcpy(it->addr, src + 5, 6);
        it->name_len  = src[11] > 32U ? 32U : src[11];
        if (it->name_len > 0) memcpy(it->name, src + 12, it->name_len);
        it->name[it->name_len] = '\0';
        off += WN_AIR_OBS_SIZE;
    }
    return true;
}

static inline size_t wn_air_encode_hb(uint8_t out[WN_AIR_HB_SIZE],
                                      const wn_node_hb_t *hb)
{
    memset(out, 0, WN_AIR_HB_SIZE);
    out[0] = WN_AIR_MAGIC0;
    out[1] = WN_AIR_MAGIC1;
    out[2] = WN_AIR_VER;
    out[3] = WN_PKT_NODE_HB;
    out[4] = hb->node_id;
    out[5] = hb->cur_ch;
    wn_put_u16(out + 6, hb->seq);
    wn_put_u32(out + 8, hb->uptime_s);
    wn_put_u32(out + 12, hb->wifi_aps);
    wn_put_u32(out + 16, hb->ble_devs);
    wn_put_u32(out + 20, hb->sweeps);
    wn_put_u32(out + 24, hb->tx_pkts);
    wn_put_u32(out + 28, hb->drops);
    memcpy(out + 32, hb->node_mac, 6);
    wn_put_u32(out + 38, wn_crc32(out, 38));
    return WN_AIR_HB_SIZE;
}

static inline bool wn_air_decode_hb(const uint8_t *buf, size_t len,
                                    wn_node_hb_t *hb)
{
    if (!buf || !hb || len < WN_AIR_HB_SIZE) return false;
    if (buf[0] != WN_AIR_MAGIC0 || buf[1] != WN_AIR_MAGIC1 ||
        buf[2] != WN_AIR_VER || buf[3] != WN_PKT_NODE_HB) return false;
    if (wn_get_u32(buf + 38) != wn_crc32(buf, 38)) return false;
    memset(hb, 0, sizeof(*hb));
    hb->node_id  = buf[4];
    hb->cur_ch   = buf[5];
    hb->seq      = wn_get_u16(buf + 6);
    hb->uptime_s = wn_get_u32(buf + 8);
    hb->wifi_aps = wn_get_u32(buf + 12);
    hb->ble_devs = wn_get_u32(buf + 16);
    hb->sweeps   = wn_get_u32(buf + 20);
    hb->tx_pkts  = wn_get_u32(buf + 24);
    hb->drops    = wn_get_u32(buf + 28);
    memcpy(hb->node_mac, buf + 32, 6);
    return true;
}

/* ---- C6 Hub <-> P4 SDIO frame encode/decode ----------------------------- */

static inline size_t c6_frame_encode(uint8_t *out, size_t out_cap,
                                     uint8_t type, uint8_t src, uint8_t flags,
                                     uint16_t seq, const void *payload, uint16_t plen)
{
    size_t total = C6_HDR_LEN + (size_t)plen + C6_CRC_LEN;
    if (!out || plen > C6_MAX_PAYLOAD || total > out_cap) return 0;
    out[0] = C6_MAGIC0;
    out[1] = C6_MAGIC1;
    out[2] = C6_PROTO_VER;
    out[3] = type;
    out[4] = src;
    out[5] = flags;
    wn_put_u16(out + 6, seq);
    wn_put_u16(out + 8, plen);
    if (plen > 0 && payload) memcpy(out + C6_HDR_LEN, payload, plen);
    wn_put_u32(out + C6_HDR_LEN + plen, wn_crc32(out, C6_HDR_LEN + plen));
    return total;
}

static inline size_t c6_encode_hub_hb(uint8_t *out, size_t out_cap, uint16_t seq,
                                      const c6_hub_hb_t *h)
{
    uint8_t pl[C6_HUB_HB_PLEN];
    memset(pl, 0, sizeof(pl));
    wn_put_u32(pl + 0, h->uptime_s);
    wn_put_u32(pl + 4, h->espnow_rx_pkts);
    wn_put_u32(pl + 8, h->obs_forwarded);
    wn_put_u32(pl + 12, h->sdio_drops);
    memcpy(pl + 16, h->hub_mac, 6);
    pl[22] = h->hub_channel;
    pl[23] = h->active_nodes_mask;
    return c6_frame_encode(out, out_cap, C6_MSG_HUB_HB, 0, 0, seq, pl, sizeof(pl));
}

static inline bool c6_decode_hub_hb(const uint8_t *pl, uint16_t plen, c6_hub_hb_t *h)
{
    if (!pl || !h || plen < C6_HUB_HB_PLEN) return false;
    memset(h, 0, sizeof(*h));
    h->uptime_s          = wn_get_u32(pl + 0);
    h->espnow_rx_pkts    = wn_get_u32(pl + 4);
    h->obs_forwarded     = wn_get_u32(pl + 8);
    h->sdio_drops        = wn_get_u32(pl + 12);
    memcpy(h->hub_mac, pl + 16, 6);
    h->hub_channel       = pl[22];
    h->active_nodes_mask = pl[23];
    return true;
}

static inline size_t c6_encode_node_obs(uint8_t *out, size_t out_cap, uint16_t seq,
                                        const c6_node_obs_t *o)
{
    uint8_t pl[C6_NODE_OBS_PLEN];
    memset(pl, 0, sizeof(pl));
    uint8_t nlen = o->name_len > 32U ? 32U : o->name_len;
    pl[0] = o->node_id;
    pl[1] = (uint8_t)o->link_rssi;
    pl[2] = o->kind;
    pl[3] = o->auth;
    pl[4] = o->channel;
    pl[5] = (uint8_t)o->obs_rssi;
    pl[6] = o->obs_flags;
    pl[7] = nlen;
    memcpy(pl + 8, o->addr, 6);
    if (nlen > 0) memcpy(pl + 14, o->name, nlen);
    return c6_frame_encode(out, out_cap, C6_MSG_NODE_OBS, o->node_id, 0, seq, pl, sizeof(pl));
}

static inline bool c6_decode_node_obs(const uint8_t *pl, uint16_t plen, c6_node_obs_t *o)
{
    if (!pl || !o || plen < C6_NODE_OBS_PLEN) return false;
    memset(o, 0, sizeof(*o));
    o->node_id   = pl[0];
    o->link_rssi = (int8_t)pl[1];
    o->kind      = pl[2];
    o->auth      = pl[3];
    o->channel   = pl[4];
    o->obs_rssi  = (int8_t)pl[5];
    o->obs_flags = pl[6];
    o->name_len  = pl[7] > 32U ? 32U : pl[7];
    memcpy(o->addr, pl + 8, 6);
    if (o->name_len > 0) memcpy(o->name, pl + 14, o->name_len);
    o->name[o->name_len] = '\0';
    return true;
}

static inline size_t c6_encode_node_hb(uint8_t *out, size_t out_cap, uint16_t seq,
                                       const c6_node_hb_t *h)
{
    uint8_t pl[C6_NODE_HB_PLEN];
    memset(pl, 0, sizeof(pl));
    pl[0] = h->node_id;
    pl[1] = (uint8_t)h->link_rssi;
    pl[2] = h->cur_ch;
    pl[3] = h->node_flags;
    wn_put_u32(pl + 4, h->uptime_s);
    wn_put_u32(pl + 8, h->wifi_aps);
    wn_put_u32(pl + 12, h->ble_devs);
    wn_put_u32(pl + 16, h->sweeps);
    wn_put_u32(pl + 20, h->tx_pkts);
    wn_put_u32(pl + 24, h->drops);
    memcpy(pl + 28, h->node_mac, 6);
    return c6_frame_encode(out, out_cap, C6_MSG_NODE_HB, h->node_id, 0, seq, pl, sizeof(pl));
}

static inline bool c6_decode_node_hb(const uint8_t *pl, uint16_t plen, c6_node_hb_t *h)
{
    if (!pl || !h || plen < C6_NODE_HB_PLEN) return false;
    memset(h, 0, sizeof(*h));
    h->node_id    = pl[0];
    h->link_rssi  = (int8_t)pl[1];
    h->cur_ch     = pl[2];
    h->node_flags = pl[3];
    h->uptime_s   = wn_get_u32(pl + 4);
    h->wifi_aps   = wn_get_u32(pl + 8);
    h->ble_devs   = wn_get_u32(pl + 12);
    h->sweeps     = wn_get_u32(pl + 16);
    h->tx_pkts    = wn_get_u32(pl + 20);
    h->drops      = wn_get_u32(pl + 24);
    memcpy(h->node_mac, pl + 28, 6);
    return true;
}

static inline size_t c6_encode_ota_ack(uint8_t *out, size_t out_cap, uint16_t seq,
                                       uint8_t cmd, int8_t status, uint32_t offset)
{
    uint8_t pl[C6_OTA_ACK_PLEN];
    memset(pl, 0, sizeof(pl));
    pl[0] = cmd;
    pl[1] = (uint8_t)status;
    wn_put_u32(pl + 4, offset);
    return c6_frame_encode(out, out_cap, C6_MSG_OTA_ACK, 0, 0, seq, pl, sizeof(pl));
}

static inline bool c6_decode_ota_ack(const uint8_t *pl, uint16_t plen, c6_ota_ack_t *a)
{
    if (!pl || !a || plen < C6_OTA_ACK_PLEN) return false;
    a->cmd    = pl[0];
    a->status = (int8_t)pl[1];
    a->offset = wn_get_u32(pl + 4);
    return true;
}

#ifdef __cplusplus
}
#endif
