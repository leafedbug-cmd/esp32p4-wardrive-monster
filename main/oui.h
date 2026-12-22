#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SURV_NONE  = 0,
    SURV_FLOCK = 1,
    SURV_RAVEN = 2,
    SURV_AXON  = 3,
    SURV_FLEET = 4,
} surv_kind_t;

/* Resolves the 24-bit IEEE OUI vendor name for `mac`, falling back to SSID/name
 * heuristics or Private MAC / Unknown OUI. Always returns a static string. */
const char *oui_lookup(const uint8_t mac[6], const char *name);

/* Classifies surveillance / ALPR / gunshot / Axon hardware by OUI + name/UUID labels. */
surv_kind_t oui_classify_surveillance(const uint8_t mac[6], const char *name, bool is_ble);

/* True for commercial cellular routers (Cradlepoint, Sierra Wireless) that
 * are common in ATMs/kiosks and should only promote to SURV_FLEET with extra
 * evidence (emergency SSID or co-occurring Axon BLE signal). */
bool oui_is_commercial_router(const uint8_t mac[6], const char *name);

/* Human-readable title and short card badge for a surv_kind_t. */
const char *oui_surv_label(surv_kind_t k);
const char *oui_surv_badge(surv_kind_t k);

/* True for high-interest watchlisted vendors or beacon names (e.g. Flock, Raven,
 * Axon, DJI, GoPro, Flipper, Pwnagotchi). */
bool oui_is_watchlist(const uint8_t mac[6], const char *name);
