# ESP32-P4 Wardrive Monster

A self-contained **wardriving logger** on the Waveshare
**ESP32-P4-WIFI6-DEV-KIT**. It continuously scans every 2.4 GHz Wi-Fi network
and BLE advertiser the onboard ESP32-C6 can hear, de-duplicates them, and
appends them to a **WiGLE-format CSV** on the microSD card — tagged with GPS
coordinates when a receiver is attached. The only thing bolted to the board is
a **4.0" touchscreen** showing live counts and a START/STOP button.

No accessories beyond the screen (and an optional GPS). The P4 has no radio of
its own; all Wi-Fi and Bluetooth is the soldered-on ESP32-C6, reached over
Espressif's hosted SDIO link.

## What it does

- **Wi-Fi survey** — active scan across all 2.4 GHz channels, forever. Every AP
  (SSID, BSSID, channel, RSSI, auth/crypto) is logged once.
- **BLE survey** — passive NimBLE scan; every advertiser (address, name, RSSI)
  logged once.
- **WiGLE CSV** on SD — the standard format WiGLE.net and most wardriving tools
  ingest directly. De-duplicated by MAC, flushed regularly so a yanked card
  loses almost nothing.
- **GPS tagging** — a plain NMEA receiver fills the lat/lon/altitude columns.
  Without one, rows log with zeroed position (still valid WiGLE).
- **Touch UI** — live Wi-Fi/BLE/sweep counts, GPS-fix state, SD free space,
  uptime, and a START/STOP button. If the screen is absent the firmware logs
  headless.

> Receive-only surveying. This logs the presence and signal of radios that are
> openly broadcasting, the same as WiGLE/Kismet. It does not join, deauth, or
> interfere with any network.

## Hardware

| Part | Detail |
|------|--------|
| Board | Waveshare ESP32-P4-WIFI6-DEV-KIT (ESP32-P4NRW32, 32 MB PSRAM, 16 MB flash) |
| Radio | Onboard ESP32-C6 (2.4 GHz Wi-Fi 6 + BLE 5) over esp_hosted SDIO |
| Screen | 4.0" 480×320 ST7796S SPI + FT6336U capacitive touch (Hosyond/LCDwiki) |
| Storage | microSD in the **P4's** slot (4-bit SDMMC, slot 0), 32 GB |
| GPS | any 9600-baud NMEA module (u-blox NEO-6M/7M/8M class), optional |

Full pin-by-pin wiring is in **[docs/WIRING.md](docs/WIRING.md)**. Short
version: the display SPI uses the free probe-bank GPIOs (2–5, 20–23), touch
shares the board I2C bus (7/8), and the GPS uses GPIO47/48. The SD card and C6
are on-board — nothing to wire.

## Build & flash

Requires **ESP-IDF 5.3+**.

```bash
idf.py set-target esp32p4
idf.py build
idf.py -p <PORT> flash monitor
```

Managed components (esp_wifi_remote, esp_hosted, LVGL, the ST7796/FT5x06
drivers) are pulled automatically on first build.

### The C6 needs current slave firmware

Wi-Fi *and* BLE both come from the C6, so if both fail at once, suspect the C6
slave image, not this code. This host expects an **esp_hosted 2.x** slave with
Wi-Fi and BT-over-VHCI enabled. Boards that shipped with pre-2.x factory
firmware must have the C6 reflashed once. If you already brought Wi-Fi up on
this board (e.g. via the companion `ESP32-P4-WIFI6-DEV-KIT-WAVESHARE` repo),
you're set.

## Log format

`/sdcard/wardrive-XXXXXXXX.csv`, WiGLE 1.4:

```
WigleWifi-1.4,appRelease=wardrive-monster,model=ESP32-P4,...
MAC,SSID,AuthMode,FirstSeen,Channel,RSSI,CurrentLatitude,CurrentLongitude,AltitudeMeters,AccuracyMeters,Type
AA:BB:CC:DD:EE:FF,"MyNet",[WPA2-PSK-CCMP][ESS],2000-01-01 00:03:12,6,-67,34.736000,-92.331000,128.0,1.2,WIFI
11:22:33:44:55:66,"Fitbit",[BLE],2000-01-01 00:03:13,0,-80,34.736000,-92.331000,128.0,1.2,BLE
```

- `Type` is `WIFI` or `BLE`.
- Without a GPS fix the four position columns are `0.0`. `FirstSeen` is a
  boot-relative clock (no RTC on this board); a GPS/RTC fix can replace it.
- Upload the file straight to WiGLE, or parse it with any CSV tool.

## Layout

```
main/
  main.c         app entry: mount SD, start radios, GPS, display, logging
  board_config.h single source of truth for every pin
  wardrive.c/.h  WiGLE CSV writer + MAC de-dup + GPS position
  wifi_scan.c/.h continuous 2.4 GHz scan task (esp_wifi over the C6)
  ble_scan.c/.h  continuous NimBLE advertisement scan
  gps.c/.h       NMEA UART parser -> position
  sdcard.c/.h    SDMMC slot-0 mount that coexists with the C6 on slot 1
  display.c/.h   ST7796 + FT6336 bring-up and the LVGL status screen
docs/WIRING.md   complete wiring tables
```

## Known limits

- **2.4 GHz only.** The C6 has no 5 GHz radio, so 5 GHz / 6 GHz / Wi-Fi 6E
  networks are invisible — they cannot be scanned.
- **Scan-based, not monitor-mode.** Logging uses active Wi-Fi scans and passive
  BLE discovery, which captures every *advertising* AP and device. True
  promiscuous 802.11 frame capture is possible on the C6 but only through a
  non-standard CustomRpc extension with custom slave firmware; it's noted as a
  future path, not wired up here.
- **No RTC.** Timestamps are boot-relative until a GPS fix is available.
