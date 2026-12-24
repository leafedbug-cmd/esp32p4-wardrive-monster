#include "oui.h"

#include <ctype.h>
#include <stddef.h>
#include <string.h>

typedef struct {
    uint32_t    prefix24;
    const char *vendor;
} oui_entry_t;

/* Real-world IEEE 24-bit OUI prefixes sorted strictly ascending by prefix24. */
static const oui_entry_t s_ouis[] = {
    { 0x00005E, "IANA" },
    { 0x00037F, "Qualcomm" },
    { 0x000456, "Motorola" },
    { 0x000C29, "VMware" },
    { 0x000C43, "Ralink" },
    { 0x000D93, "Apple" },
    { 0x000F66, "Cisco" },
    { 0x001132, "Synology" },
    { 0x001175, "Intel" },
    { 0x0011F6, "Sierra Wireless" },
    { 0x001217, "Linksys" },
    { 0x001310, "Linksys" },
    { 0x00143E, "Sierra Wireless" },
    { 0x0014BF, "Linksys" },
    { 0x00156D, "Ubiquiti" },
    { 0x001570, "WatchGuard" },
    { 0x001788, "Philips Hue" },
    { 0x00180A, "Meraki" },
    { 0x001A11, "Google" },
    { 0x001B63, "Apple" },
    { 0x001D7E, "Linksys" },
    { 0x001E52, "Apple" },
    { 0x001FF3, "Apple" },
    { 0x0021E9, "Apple" },
    { 0x002241, "Apple" },
    { 0x002312, "Apple" },
    { 0x00236C, "Apple" },
    { 0x002436, "Apple" },
    { 0x002500, "Apple" },
    { 0x00250C, "Apple" },
    { 0x0025BC, "Apple" },
    { 0x0025DF, "Axon Ent." },
    { 0x0026B0, "Apple" },
    { 0x0026BB, "Apple" },
    { 0x002722, "Ubiquiti" },
    { 0x003044, "Cradlepoint" },
    { 0x005056, "VMware" },
    { 0x0050F2, "Microsoft" },
    { 0x00E04C, "Realtek" },
    { 0x00F48D, "Flock Safety" },
    { 0x0418D6, "Ubiquiti" },
    { 0x04A151, "Netgear" },
    { 0x04D4C4, "Asus" },
    { 0x04D9F5, "Asus" },
    { 0x080028, "Texas Instr." },
    { 0x083A88, "Flock Falcon" },
    { 0x08606E, "Asus" },
    { 0x08863B, "Belkin" },
    { 0x0C47C9, "Amazon" },
    { 0x0C8063, "TP-Link" },
    { 0x0C8BFD, "Intel" },
    { 0x0CEAF6, "Cisco" },
    { 0x101331, "Technicolor" },
    { 0x1027F5, "TP-Link" },
    { 0x10BF48, "Asus" },
    { 0x10C4CA, "Netgear" },
    { 0x14223B, "Sagemcom" },
    { 0x1459C0, "Apple" },
    { 0x145AFC, "Flock Safety" },
    { 0x149182, "Belkin" },
    { 0x14B5CD, "Flock Safety" },
    { 0x14CC20, "TP-Link" },
    { 0x186590, "Apple" },
    { 0x18B430, "Google Nest" },
    { 0x18D6C7, "TP-Link" },
    { 0x18E829, "Ubiquiti" },
    { 0x18FE34, "Espressif" },
    { 0x1C3BF3, "TP-Link" },
    { 0x1C61B4, "TP-Link" },
    { 0x1C872C, "Asus" },
    { 0x20DFB9, "Google" },
    { 0x240AC4, "Espressif" },
    { 0x245A4C, "Ubiquiti" },
    { 0x2462AB, "Espressif" },
    { 0x246F28, "Espressif" },
    { 0x24A160, "Espressif" },
    { 0x24B2B9, "Flock Safety" },
    { 0x286C07, "Xiaomi" },
    { 0x2887BA, "TP-Link" },
    { 0x28CFE9, "Apple" },
    { 0x2C3033, "Netgear" },
    { 0x2CAA8E, "Wyze" },
    { 0x2CF05D, "Intel" },
    { 0x3085A9, "Asus" },
    { 0x30AEA4, "Espressif" },
    { 0x30B5C2, "TP-Link" },
    { 0x347E5C, "Sonos" },
    { 0x34E894, "TP-Link" },
    { 0x382C4A, "Asus" },
    { 0x388B59, "Google" },
    { 0x38C986, "Apple" },
    { 0x3C22FB, "Apple" },
    { 0x3C3786, "Netgear" },
    { 0x3C5AB4, "Google" },
    { 0x3C71BF, "Espressif" },
    { 0x3C9180, "Flock Safety" },
    { 0x40313C, "Xiaomi" },
    { 0x40A2DB, "Amazon" },
    { 0x40B076, "Asus" },
    { 0x44650D, "Amazon" },
    { 0x44D9E7, "Ubiquiti" },
    { 0x4827EA, "Flock Safety" },
    { 0x485519, "Espressif" },
    { 0x4865EE, "Google" },
    { 0x4C5E0C, "MikroTik" },
    { 0x4CEDFB, "Asus" },
    { 0x50C7BF, "TP-Link" },
    { 0x50EB71, "Intel" },
    { 0x544A16, "Texas Instr." },
    { 0x546009, "Google" },
    { 0x54A050, "Asus" },
    { 0x54AF97, "TP-Link" },
    { 0x5800E3, "Flock Safety" },
    { 0x588E81, "Flock Safety" },
    { 0x58B035, "Apple" },
    { 0x58D9D5, "Tenda" },
    { 0x5C4979, "AVM" },
    { 0x5C93A2, "Flock Safety" },
    { 0x5CAADF, "Sonos" },
    { 0x5CCF7F, "Espressif" },
    { 0x600194, "Espressif" },
    { 0x6038E0, "Belkin" },
    { 0x60601F, "DJI" },
    { 0x60A44C, "Asus" },
    { 0x60E327, "TP-Link" },
    { 0x641666, "Google Nest" },
    { 0x646E69, "Flock Safety" },
    { 0x647002, "TP-Link" },
    { 0x6854FD, "Amazon" },
    { 0x689E19, "Texas Instr." },
    { 0x68C63A, "Espressif" },
    { 0x68FF7B, "TP-Link" },
    { 0x6C5AB5, "TCL" },
    { 0x700894, "Flock Safety" },
    { 0x703A51, "Xiaomi" },
    { 0x704F57, "TP-Link" },
    { 0x7085C2, "ASRock" },
    { 0x70886B, "Roku" },
    { 0x70B3D5, "IEEE Reg." },
    { 0x70C94E, "Flock Safety" },
    { 0x7440BB, "eero" },
    { 0x744CA1, "Flock Safety" },
    { 0x7483C2, "Ubiquiti" },
    { 0x74AC5F, "Xiaomi" },
    { 0x74ACB9, "Ubiquiti" },
    { 0x74DA38, "Edimax" },
    { 0x7811DC, "Xiaomi" },
    { 0x7828CA, "Sonos" },
    { 0x784F43, "Apple" },
    { 0x788A20, "Ubiquiti" },
    { 0x7C10C9, "Asus" },
    { 0x7C2F80, "Gigaset" },
    { 0x7C8BCA, "TP-Link" },
    { 0x7C9EBD, "Espressif" },
    { 0x7CA7B0, "Samsung" },
    { 0x7CDFA1, "Espressif" },
    { 0x802AA8, "Ubiquiti" },
    { 0x803049, "Flock Safety" },
    { 0x80646F, "Ring" },
    { 0x807D3A, "Espressif" },
    { 0x826BF2, "Flock Safety" },
    { 0x840D8E, "Espressif" },
    { 0x8416F9, "TP-Link" },
    { 0x842096, "Wyze" },
    { 0x84CCA8, "Espressif" },
    { 0x84D81B, "TP-Link" },
    { 0x84F3EB, "Espressif" },
    { 0x88366C, "EFM" },
    { 0x8871B1, "ARRIS" },
    { 0x8C4500, "Murata" },
    { 0x8C8590, "Apple" },
    { 0x8CE2DA, "ARRIS" },
    { 0x9035EA, "Flock Safety" },
    { 0x909A4A, "TP-Link" },
    { 0x940853, "Flock Safety" },
    { 0x94103E, "Belkin" },
    { 0x9483C4, "GL.iNet" },
    { 0x94B97E, "Espressif" },
    { 0x94E36D, "Verkada" },
    { 0x9809CF, "Roku" },
    { 0x98D863, "Sagemcom" },
    { 0x98DA00, "Sagemcom" },
    { 0x98F4AB, "Espressif" },
    { 0x9C2F9D, "Flock Safety" },
    { 0x9C9C1F, "Espressif" },
    { 0xA020A6, "Espressif" },
    { 0xA036BC, "Asus" },
    { 0xA040A0, "Netgear" },
    { 0xA06391, "Netgear" },
    { 0xA42BB0, "TP-Link" },
    { 0xA47733, "Google" },
    { 0xA483E7, "Apple" },
    { 0xA4CF12, "Espressif" },
    { 0xA4E57C, "Espressif" },
    { 0xA842A1, "TP-Link" },
    { 0xA851AB, "Apple" },
    { 0xAC15A2, "TP-Link" },
    { 0xAC67B2, "Espressif" },
    { 0xAC84C6, "TP-Link" },
    { 0xACBC32, "Apple" },
    { 0xB04E26, "TP-Link" },
    { 0xB06EBF, "Asus" },
    { 0xB09575, "TP-Link" },
    { 0xB0BE76, "TP-Link" },
    { 0xB41E52, "Flock Safety" },
    { 0xB42E99, "Gigabyte" },
    { 0xB4E62D, "Espressif" },
    { 0xB4FBE4, "Ubiquiti" },
    { 0xB81EA4, "Flock Safety" },
    { 0xB827EB, "Rasp. Pi" },
    { 0xB83532, "Flock Safety" },
    { 0xB8D61A, "Espressif" },
    { 0xB8ECA3, "ZyXEL" },
    { 0xBC325F, "Samsung" },
    { 0xBC5FF4, "ASRock" },
    { 0xBC926B, "Apple" },
    { 0xBCFF4D, "Espressif" },
    { 0xC025E9, "TP-Link" },
    { 0xC03532, "Flock Safety" },
    { 0xC049EF, "Espressif" },
    { 0xC05627, "Belkin" },
    { 0xC0B5D7, "Chicony" },
    { 0xC44F33, "Espressif" },
    { 0xC4AD34, "MikroTik" },
    { 0xC82E18, "Espressif" },
    { 0xC83A35, "Tenda" },
    { 0xC8F09E, "Espressif" },
    { 0xCC50E3, "Espressif" },
    { 0xCC7B5C, "Espressif" },
    { 0xD03745, "TP-Link" },
    { 0xD03957, "Flock Safety" },
    { 0xD073D5, "LIFX" },
    { 0xD411D6, "ShotSpotter" },
    { 0xD4351D, "Technicolor" },
    { 0xD46E0E, "TP-Link" },
    { 0xD48AFC, "GoPro" },
    { 0xD83ADD, "Rasp. Pi" },
    { 0xD850E6, "Asus" },
    { 0xD8A01D, "Espressif" },
    { 0xD8BFC0, "Espressif" },
    { 0xD8F3BC, "Flock Safety" },
    { 0xDC2632, "Apple" },
    { 0xDC4F22, "Espressif" },
    { 0xDCA632, "Rasp. Pi" },
    { 0xE00AF6, "Flock Safety" },
    { 0xE04F43, "Sagemcom" },
    { 0xE05A1B, "Espressif" },
    { 0xE063DA, "Ubiquiti" },
    { 0xE45F01, "Rasp. Pi" },
    { 0xE465B8, "Espressif" },
    { 0xE4AAEA, "Flock Safety" },
    { 0xE4F042, "Google" },
    { 0xE89F6D, "Espressif" },
    { 0xE8D0FC, "Flock Safety" },
    { 0xE8F60A, "Espressif" },
    { 0xEC1BBD, "Flock Safety" },
    { 0xEC6260, "Espressif" },
    { 0xEC94CB, "Espressif" },
    { 0xECFA9B, "Espressif" },
    { 0xF0038C, "AzureWave" },
    { 0xF09FC2, "Ubiquiti" },
    { 0xF0F5BD, "Espressif" },
    { 0xF412FA, "Espressif" },
    { 0xF46ADD, "Flock Safety" },
    { 0xF4CFA2, "Espressif" },
    { 0xF4F26D, "TP-Link" },
    { 0xF4F5D8, "Google" },
    { 0xF4F5E8, "Google" },
    { 0xF8B156, "Dell" },
    { 0xFC3497, "Asus" },
    { 0xFC8F90, "Samsung" },
    { 0xFCECD9, "Ubiquiti" },
};

static bool has_ci(const char *hay, const char *needle)
{
    if (!hay || !needle || !*needle) return false;
    size_t nlen = strlen(needle);
    for (const char *p = hay; *p; p++) {
        size_t i = 0;
        while (i < nlen && p[i] &&
               tolower((unsigned char)p[i]) == tolower((unsigned char)needle[i])) {
            i++;
        }
        if (i == nlen) return true;
    }
    return false;
}

const char *oui_lookup(const uint8_t mac[6], const char *name)
{
    uint32_t p24 = ((uint32_t)mac[0] << 16) | ((uint32_t)mac[1] << 8) | (uint32_t)mac[2];

    size_t lo = 0;
    size_t hi = sizeof(s_ouis) / sizeof(s_ouis[0]);
    while (lo < hi) {
        size_t mid = lo + (hi - lo) / 2;
        if (s_ouis[mid].prefix24 == p24) return s_ouis[mid].vendor;
        if (s_ouis[mid].prefix24 < p24)  lo = mid + 1;
        else                             hi = mid;
    }

    if (name && name[0]) {
        if (has_ci(name, "verizon"))                            return "Verizon";
        if (has_ci(name, "xfinity") || has_ci(name, "comcast")) return "Comcast";
        if (has_ci(name, "spectrum"))                           return "Charter";
        if (has_ci(name, "att"))                                return "AT&T";
        if (has_ci(name, "roku"))                               return "Roku";
        if (has_ci(name, "sonos"))                              return "Sonos";
        if (has_ci(name, "ring"))                               return "Ring";
        if (has_ci(name, "hue"))                                return "Philips Hue";
        if (has_ci(name, "eero"))                               return "eero";
        if (has_ci(name, "dji"))                                return "DJI";
        if (has_ci(name, "gopro"))                              return "GoPro";
        if (has_ci(name, "axon") || has_ci(name, "taser") ||
            has_ci(name, "bwcdevice"))                          return "Axon Ent.";
        if (has_ci(name, "raven") || has_ci(name, "shotspotter") ||
            has_ci(name, "soundthinking"))                      return "ShotSpotter";
        if (has_ci(name, "flock") || has_ci(name, "penguin"))   return "Flock Safety";
        if (has_ci(name, "airtag") || has_ci(name, "iphone") ||
            has_ci(name, "ipad")   || has_ci(name, "macbook"))  return "Apple";
    }

    if (mac[0] & 0x02) return "Private MAC";
    return "Unknown OUI";
}

static bool is_consumer_non_surv_name(const char *name)
{
    if (!name || !name[0]) return false;
    return has_ci(name, "clickshare") ||
           has_ci(name, "land cruiser") ||
           has_ci(name, "fj cruiser") ||
           has_ci(name, "pt cruiser") ||
           has_ci(name, "wfh") ||
           has_ci(name, "guest") ||
           has_ci(name, "xfinity") ||
           has_ci(name, "roku") ||
           has_ci(name, "carplay");
}

surv_kind_t oui_classify_surveillance(const uint8_t mac[6], const char *name, bool is_ble)
{
    if (name && name[0]) {
        if (has_ci(name, "flock raven") || has_ci(name, "shotspotter") ||
            has_ci(name, "soundthinking") ||
            (has_ci(name, "raven") && !is_consumer_non_surv_name(name))) {
            return SURV_RAVEN;
        }
        if (has_ci(name, "flock") || has_ci(name, "penguin") ||
            has_ci(name, "fs ext battery") || has_ci(name, "fsext")) {
            return SURV_FLOCK;
        }
        /* Check Axon Fleet / Signal Vehicle before generic "axon" so explicit
         * in-car SSIDs classify as SURV_FLEET while 00:25:DF / bodycams / TASERs
         * light up SURV_AXON. */
        if (has_ci(name, "axon fleet") || has_ci(name, "signal vehicle")) {
            return SURV_FLEET;
        }
        if (has_ci(name, "axon") || has_ci(name, "taser") ||
            has_ci(name, "bwcdevice") || has_ci(name, "signal sidearm")) {
            return SURV_AXON;
        }
        if (!is_consumer_non_surv_name(name) &&
            (has_ci(name, "watchguard") || has_ci(name, "vigilant") ||
             has_ci(name, "elsag") || has_ci(name, "cradlepoint") ||
             has_ci(name, "sierra wireless") ||
             has_ci(name, "airlink") || has_ci(name, "mp70") ||
             has_ci(name, "xr80") || has_ci(name, "xr90") ||
             has_ci(name, "getac") || has_ci(name, "whelen") ||
             has_ci(name, "fedsig") || has_ci(name, "federal signal") ||
             has_ci(name, "rocketiot") || has_ci(name, "firstnet") ||
             has_ci(name, "police") || has_ci(name, "sheriff") ||
             has_ci(name, "patrol") || has_ci(name, "cruiser") ||
             has_ci(name, "ambulance") || has_ci(name, "paramedic") ||
             has_ci(name, "firedept") || has_ci(name, "fire-dept") ||
             has_ci(name, "ems-") || has_ci(name, "medic-") ||
             has_ci(name, "motorola m500") ||
             has_ci(name, "in-car"))) {
            return SURV_FLEET;
        }
    }

    const char *v = oui_lookup(mac, name);
    if (strcmp(v, "ShotSpotter") == 0)  return SURV_RAVEN;
    if (strcmp(v, "Axon Ent.") == 0)    return SURV_AXON;
    if (strcmp(v, "Flock Safety") == 0) {
        if (is_consumer_non_surv_name(name)) return SURV_NONE;
        return SURV_FLOCK;
    }
    if (strcmp(v, "Flock Falcon") == 0) {
        if (is_ble || is_consumer_non_surv_name(name)) return SURV_NONE;
        return SURV_FLOCK;
    }
    if (strcmp(v, "WatchGuard") == 0) {
        return SURV_FLEET;
    }
    return SURV_NONE;
}

bool oui_is_commercial_router(const uint8_t mac[6], const char *name)
{
    const char *v = oui_lookup(mac, name);
    return (strcmp(v, "Cradlepoint") == 0 || strcmp(v, "Sierra Wireless") == 0);
}

const char *oui_surv_label(surv_kind_t k)
{
    switch (k) {
    case SURV_FLOCK: return "FLOCK ALPR";
    case SURV_RAVEN: return "FLOCK RAVEN";
    case SURV_AXON:  return "AXON SIGNAL";
    case SURV_FLEET: return "FLEET EMERG";
    default:         return "CLEAR";
    }
}

const char *oui_surv_badge(surv_kind_t k)
{
    switch (k) {
    case SURV_FLOCK: return "FLOCK";
    case SURV_RAVEN: return "RAVEN";
    case SURV_AXON:  return "AXON";
    case SURV_FLEET: return "FLEET";
    default:         return "WATCH";
    }
}

bool oui_is_watchlist(const uint8_t mac[6], const char *name)
{
    if (oui_classify_surveillance(mac, name, false) != SURV_NONE) {
        return true;
    }
    const char *v = oui_lookup(mac, name);
    if (strcmp(v, "DJI") == 0 || strcmp(v, "GoPro") == 0) {
        return true;
    }
    if (name && name[0]) {
        if (has_ci(name, "flipper") || has_ci(name, "pwnagotchi") ||
            has_ci(name, "dji")     || has_ci(name, "gopro")) {
            return true;
        }
    }
    return false;
}
