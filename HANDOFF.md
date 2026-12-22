# Handoff Notes

Current state of `esp32p4-wardrive-monster` for resuming work on another machine.

## Architecture

- **Unified P4 Base Rig (`source_id = 0`):**
  - **ESP32-P4** (Waveshare `ESP32-P4-WIFI6-DEV-KIT` Rev 1.2) — main orchestrator, display, GPS, microSD logger.
  - **Onboard ESP32-C6** (`ESP32-C6FH8`, SDMMC Slot 1: `GPIO14..19`, `C6_CHIP_PU = GPIO54`, `C6_IO2 = GPIO6`) — dedicated **ESP-NOW hub** parked on Channel 1 forwarding node observations/heartbeats to the P4 over SDIO (`c6_hub/`).
  - **Seeed XIAO ESP32-C5** (`UART2` `GPIO32/33` @ `921600`) — dedicated **5 GHz Wi-Fi 6 scanner** (`c5_coprocessor/`). All Matter/BLE and Thread/Zigbee (`802.15.4`) detection removed.
  - **Pro Micro nRF52840** (`UART3` `GPIO26/27` @ `115200`) — BLE 5 scanner (`nrf52840_ble/`).
  - **GPS** (`UART1` `GPIO48/47` @ `9600`) and **microSD** (SDMMC Slot 0).
- **External Wireless Node 1 (`source_id = 1`):**
  - **Lonely Binary ESP32-WROOM-32UE Gold Edition** (`node1_wroom/`) — unwired remote node scanning 2.4 GHz Wi-Fi (ch 1–13) + passive BLE 4.2 and reporting over **ESP-NOW (Channel 1)** to the onboard C6 hub. Extensible to `Node 2..8`.

## Completed, Built & Verified

- `shared/node_proto.h` — Shared little-endian + IEEE CRC32 protocol for ESP-NOW air frames (`WN_ESPNOW_CHANNEL = 1`, `HUB_BEACON = 0x01`, `NODE_BATCH = 0x02`, `NODE_HB = 0x03`), C6↔P4 `0xA5 0x5A` (`ver=1`) SDIO stream frames (`C6_MSG_HUB_HB = 0x10`, `C6_MSG_NODE_OBS = 0x11`, `C6_MSG_NODE_HB = 0x12`), and SDIO OTA commands (`0x20..0x23`).
- `c5_coprocessor/` — Stripped NimBLE/Matter and IEEE 802.15.4/Thread code; built with ESP-IDF v5.5.5, flashed to XIAO ESP32-C5, and verified live scanning 5 GHz APs.
- `node1_wroom/` — Built with ESP-IDF v5.5.5, flashed to ESP32-WROOM-32UE (`Node 1`), and verified sweeping 2.4 GHz Wi-Fi + BLE and transmitting ESP-NOW packets on Channel 1 (`hub=search`, `drops=0`).
- `c6_hub/` — Dedicated ESP32-C6 ESP-NOW hub + SDIO stream forwarder + dual-OTA handler (4 MB dual-OTA partition table). Builds cleanly with ESP-IDF v5.5.5. **Not yet flashed to onboard C6.**
- `main/` — P4 firmware updated with `node_fleet.c/.h`, `c6_sdio.c/.h`, `c5_link.c`, `rf_intel.c/.h`, `wardrive.c/.h`, `display.c/.h` (`N1` top-bar pill, `NODES` tab, `C6 HUB` / `C5 5GHZ` / `NRF BLE5` radio cards, `P4` / `N1` / `P4+N1` source tags), plus `eth_tools`, `usb_tools`, `alpr_db`, `gps`, `oui`, and `sdcard`. Built, flashed to ESP32-P4, and verified live:
  - `c5=online` (5 GHz-only XIAO C5 over `UART2`)
  - `nrf=online` (Pro Micro nRF52840 over `UART3`)
  - `gps=sky` (NMEA online, `ANTENNA OK`)
  - microSD mounted and logging `wardrive-XXXX.csv`
  - `c6=legacy` (onboard C6 is still running the previous `0xA5 0x5A` SDIO slave scanner firmware)

## Remaining Work

1. **Flash `c6_hub` onto the onboard ESP32-C6 over SDIO via the P4** (no pad wiring).
   - Note: The onboard C6 is currently running `bugdar_p4/c6_sensor` (`0xA5 0x5A` `ver=1` SDIO slave stream, emitting `type=0x01` AP and `type=0x03` 20-byte heartbeat frames). Its `sdio_rx_drain_task` only drains/recycles incoming host packets without handling OTA commands, whereas `esp_hosted` slave firmware supported `esp_hosted_slave_ota_*` over RPC.
   - Check the target board's boot state/partition table and flash `c6_hub` using the SDIO path available for that board; verify `c6_hub`'s dual-OTA handler works for subsequent updates via `/sdcard/c6_hub.bin` + `/sdcard/c6_update.flag`.
2. **Verify end-to-end links after `c6_hub` boots:**
   - **Node 1 serial:** `Locked to C6 hub <MAC> (ch 1)` and `node1 hub=LOCKED wifi=... ble=... tx=... drops=0`.
   - **P4 serial telemetry:** `c6=hub(...)`, `n1=online`, `c5=online(...)`, `nrf=online(...)`, `gps=...`, `sd_free=... wardrive-XXXX.csv`.

## Toolchain

- ESP-IDF **v5.5.5** (`idf.py build` for `main/`, `c5_coprocessor/`, `c6_hub/`, and `node1_wroom/`).
