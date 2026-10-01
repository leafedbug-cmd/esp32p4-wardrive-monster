# Wiring — ESP32-P4 Wardrive Monster

Everything hangs off the Waveshare **ESP32-P4-WIFI6-DEV-KIT** 40-pin GPIO
header (**P6**). Two external things get wired: the **4.0" ST7796S + FT6336U
touch screen** and your **NMEA GPS**. Wi-Fi/BLE is the onboard ESP32-C6 (no
wiring), and logging goes to the microSD card in the **P4's own slot** (no
wiring — it's the on-board socket, not the screen's SD slot).

> **Read this first — physical pin positions.** The GPIO *numbers* below are
> taken straight from the board schematic and are correct. On the P6 header the
> signal labels sit half a row off their pin, so instead of counting header
> holes, **match each wire to the GPIO number printed on the board
> silkscreen** (or the Waveshare wiki header photo). Pin 1 of P6 is `5V` and
> pin 2 is `3V3`; those two power pins are the only anchors you need.

---

## 1. Display + touch — the 14-pin screen module → P4

The Hosyond/LCDwiki 4.0" module has a 14-pin 2.54 mm header. Its pinout
(module side) and where each pin goes on the P4:

| # | Module pin | Signal | → P4 GPIO | Notes |
|---|-----------|--------|-----------|-------|
| 1 | VCC | Power | **3V3** | See power note below |
| 2 | GND | Ground | **GND** | Any header GND |
| 3 | LCD_CS | SPI chip select | **GPIO5** | |
| 4 | LCD_RST | Display reset | **GPIO21** | |
| 5 | LCD_RS | Data/command (DC) | **GPIO20** | |
| 6 | SDI(MOSI) | SPI data in | **GPIO3** | |
| 7 | SCK | SPI clock | **GPIO2** | |
| 8 | LED | Backlight enable | **GPIO22** | |
| 9 | SDO(MISO) | SPI data out | **GPIO4** | |
| 10 | CTP_SCL | Touch I2C clock | **GPIO8** | shared board I2C |
| 11 | CTP_RST | Touch reset | **GPIO46** | |
| 12 | CTP_SDA | Touch I2C data | **GPIO7** | shared board I2C |
| 13 | CTP_INT | Touch interrupt | **GPIO23** | |
| 14 | SD_CS | Module's SD card | **— leave open** | we use the P4's SD slot |

The display SPI sits entirely on the board's free "probe bank" (GPIO2–5,
GPIO20–23), which the Waveshare design leaves clear of Ethernet, the C6 SDIO
link, both USB pairs, audio, and boot straps. Touch I2C rides the board's
existing I2C bus (GPIO7/8), where it coexists with the onboard ES8311 codec.

**Power note (important):** power the module from **3V3**, not 5V. The P4's
GPIOs are 3.3 V and the module's return lines (MISO, CTP_SDA, CTP_INT) would
otherwise risk swinging toward 5 V through the module's level shifter. At 3.3 V
the backlight is a touch dimmer but everything is unambiguously safe. If you
later want maximum brightness at 5 V, add series resistors on those three
return lines or confirm the module clamps them to 3.3 V.

---

## 2. GPS — NMEA UART module → P4

Your existing receiver (u-blox NEO-6M/7M/8M class, 9600-baud NMEA, the same one
the earlier Bruce/P4 builds used). Four wires:

| GPS pin | → P4 | Notes |
|---------|------|-------|
| VCC | **3V3** | NEO modules are happy at 3.3 V |
| GND | **GND** | |
| TX  | **GPIO48** | P4 UART1 **RX** (P4 listens here) |
| RX  | **GPIO47** | P4 UART1 **TX** (only needed to reconfigure the GPS) |

GPIO47/48 are the two otherwise-unused free header pins. If your GPS only
exposes TX (common), just wire VCC/GND/TX and skip the RX wire — logging fixes
only needs the P4 to *receive*. Fixes auto-populate the latitude/longitude/
altitude columns of the WiGLE CSV; until the first fix, rows log with zeroed
position (still valid WiGLE).

---

## 3. microSD — no wiring

The 32 GB card goes in the **P4 dev-kit's own microSD socket**. It's driven on
the P4's SDMMC **slot 0** (4-bit) while the C6 radio uses **slot 1**, so the
card and Wi-Fi run at the same time. Board pins, for reference only (fixed in
hardware, nothing to wire):

| SD signal | P4 GPIO | | SD signal | P4 GPIO |
|-----------|---------|--|-----------|---------|
| CLK | GPIO43 | | D0 | GPIO39 |
| CMD | GPIO44 | | D1 | GPIO40 |
| PWR_EN | GPIO45 | | D2 | GPIO41 |
| | | | D3 | GPIO42 |

---

## 4. Wi-Fi / BLE — no wiring

The ESP32-C6 is soldered to the board and talks to the P4 over an internal
4-bit SDIO link (GPIO14–19 + CHIP_PU on GPIO54). Nothing to wire; it just needs
current `esp_hosted` 2.x slave firmware on the C6 (see `README.md`).

---

## Full P4 GPIO budget for this build

| GPIO | Use | | GPIO | Use |
|------|-----|--|------|-----|
| 2 | LCD SCK | | 20 | LCD DC/RS |
| 3 | LCD MOSI | | 21 | LCD RST |
| 4 | LCD MISO | | 22 | LCD backlight |
| 5 | LCD CS | | 23 | Touch INT |
| 7 | I2C SDA / touch | | 46 | Touch RST |
| 8 | I2C SCL / touch | | 47 | GPS TX (P4→GPS) |
| 39–45 | microSD (on-board) | | 48 | GPS RX (GPS→P4) |
| 14–19, 54 | C6 SDIO (on-board) | | 6 | C6 IO2 (reserved) |

Free header pins left over for future accessories: GPIO32, GPIO33 (I3C bus),
and the USB-OTG pair GPIO26/27 if not used for USB.
