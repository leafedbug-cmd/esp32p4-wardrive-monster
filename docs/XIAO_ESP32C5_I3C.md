# Seeed Studio XIAO ESP32-C5 — Specs, Pinout & Connecting to the ESP32-P4 `I3C` Port

Reference guide for adding a **Seeed Studio XIAO ESP32-C5** to the **Waveshare `ESP32-P4-WIFI6-DEV-KIT` (`Rev1.2`)** via the P4's **`I3C` port (`GPIO32` / `GPIO33`)**.

## Why Pair a XIAO ESP32-C5 with the ESP32-P4?

The Waveshare ESP32-P4 board's onboard **ESP32-C6** (over `esp_hosted` SDIO) only provides **2.4 GHz Wi-Fi 6** and **BLE 5** (and `esp_hosted` does not bridge the C6's 802.15.4 PHY). Adding a XIAO ESP32-C5 as an external radio co-processor unlocks two capabilities the onboard C6 cannot do:

- **5 GHz Wi-Fi 6** (dual-band 2.4 GHz + 5 GHz, 802.11a/n/ac/ax)
- **IEEE 802.15.4** (Zigbee 3.0 / Thread / Matter-over-Thread)

> **Important Silicon Compatibility Finding (ESP32-P4 `I3C` vs. ESP32-C5):**
> Verified directly in ESP-IDF v6.1 (`soc/soc_caps.h`):
> - **ESP32-P4** has native MIPI I3C Master hardware (`SOC_I3C_MASTER_SUPPORTED = 1`) on `GPIO32` (`SCL`) and `GPIO33` (`SDA`).
> - **ESP32-C5** has **no I3C hardware peripheral** — it provides `I2C` (`1× HP + 1× LP`, with slave support), `UART` (`2×`), `SPI`, and `SDIO` slave.
>
> Because the C5 lacks an I3C target controller, you cannot run native I3C SDR (`12.5 MHz` / `ENTDAA` / `IBI`) between the two chips. However, **`GPIO32` and `GPIO33` on the P4's `I3C` port are full GPIO-matrix pins**, so you can wire the XIAO ESP32-C5 straight into that port using **high-speed UART (recommended)**, **standard `I2C_NUM_1`**, or **`esp_driver_i3c` in legacy-I2C mode**.

---

## 1. Seeed Studio XIAO ESP32-C5 — Hardware Specifications

| Spec | Detail |
| :--- | :--- |
| **Module / SoC** | Espressif **ESP32-C5** (`ESP32-C5HR8` variant) |
| **CPU** | 32-bit RISC-V single-core HP processor up to **240 MHz** + LP RISC-V core |
| **On-Chip Memory** | **384 KB** SRAM, **320 KB** ROM, **16 KB** LP SRAM |
| **Flash** | **8 MB** QSPI Flash |
| **PSRAM** | **8 MB** PSRAM |
| **Wi-Fi** | Dual-band **Wi-Fi 6** (**2.4 GHz & 5 GHz**, IEEE 802.11 a/b/g/n/ac/ax) |
| **Bluetooth** | **Bluetooth 5 (LE)** & Bluetooth Mesh |
| **802.15.4 Radio** | Integrated **IEEE 802.15.4** (Zigbee 3.0, Thread, Matter) |
| **RF / Antenna** | Onboard **U.FL** connector for external dual-band (`2.4 / 5 GHz`) antenna *(never transmit/active-scan without an antenna attached)* |
| **Edge I/O** | **11 digital/PWM pins** (`D0`–`D10`), `1× I2C`, `1× SPI`, `2× UART` |
| **ADC** | **5 ADC channels** total (edge + backside pads) |
| **Backside Pads** | JTAG (`MTMS`, `MTDI`, `MTCK`, `MTDO`), `D11/A5` (`GPIO6`), `BAT+` / `BAT-` |
| **Onboard UI** | User LED **`L`** (`GPIO27`, active low), Charge LED **`C`**, **`BOOT`** button (`GPIO28`), **`RESET`** (`CHIP_EN`) |
| **Power** | USB Type-C (`5V` VBUS), onboard `3.3V` LDO regulator, integrated LiPo charger; deep-sleep down to **~15 µA** |
| **Security** | Secure Boot V2, Flash Encryption, hardware AES / SHA / HMAC / Digital Signature |
| **Dimensions** | `21 × 17.8 mm` (standard 14-pin XIAO footprint) |

---

## 2. XIAO ESP32-C5 Complete Pinout

### Edge Header (`14` pins total: `D0`–`D10` + `3V3`, `GND`, `5V`)

| XIAO Pin | ESP32-C5 GPIO | Default Function | Alternate / Notes |
| :--- | :--- | :--- | :--- |
| **`D0`** | `GPIO1` | `A0` / `LP_GPIO1` | `ADC1_CH0`, PWM, `LP_UART_DSRN` |
| **`D1`** | `GPIO0` | `LP_GPIO0` | PWM, `LP_UART_DTRN` |
| **`D2`** | `GPIO25` | Digital I/O | PWM — **Strapping pin** (do not pull hard during boot) |
| **`D3`** | `GPIO7` | Digital I/O | PWM, `SDIO_DATA1` — **Strapping pin** |
| **`D4`** | `GPIO23` | **`I2C SDA`** | PWM |
| **`D5`** | `GPIO24` | **`I2C SCL`** | PWM |
| **`D6`** | `GPIO11` | **`UART TX`** | PWM |
| **`D7`** | `GPIO12` | **`UART RX`** | PWM |
| **`D8`** | `GPIO8` | **`SPI SCK`** | `SDIO_DATA0`, PWM |
| **`D9`** | `GPIO9` | **`SPI MISO`** | `SDIO_CLK`, PWM |
| **`D10`** | `GPIO10` | **`SPI MOSI`** | `SDIO_CMD`, PWM |
| **`3V3`** | — | 3.3 V rail | Regulated 3.3 V output (or 3.3 V input when USB/5V disconnected) |
| **`GND`** | — | Ground | Common reference |
| **`5V`** | — | 5 V rail | USB VBUS (or 5 V supply input into onboard 3.3 V regulator) |

### Backside Pads & Internal Board Signals

| Pad / Signal | ESP32-C5 GPIO | Function / Warning |
| :--- | :--- | :--- |
| **`MTMS`** | `LP_GPIO2` | JTAG Test Mode Select |
| **`MTDI`** | `LP_GPIO3` | JTAG Test Data In |
| **`MTCK`** | `LP_GPIO4` | JTAG Test Clock |
| **`MTDO`** | `LP_GPIO5` | JTAG Test Data Out |
| **`D11` / `A5`** | `GPIO6` | Backside GPIO / ADC / battery voltage divider (`1:2`) |
| **`BAT+` / `BAT-`** | — | LiPo battery input & charger terminals |
| **User LED (`L`)** | `GPIO27` | Active-low onboard status LED |
| **BOOT Button (`B`)** | `GPIO28` | Hold during reset for USB/UART ROM bootloader |

> **JTAG Back-Pad Warning:** Do not assign `MTMS`/`MTDI`/`MTCK`/`MTDO` (`GPIO2`–`GPIO5`) as deep-sleep wake sources, or you risk locking out JTAG debugging and complicating flashing during low-power testing.

---

## 3. Waveshare `ESP32-P4-WIFI6-DEV-KIT (Rev1.2)` `I3C` Port

On your `Rev1.2` board, the **`I3C`** port is the **top 4-pin JST SH 1.0 mm socket** stacked directly above the `I2C` SH 1.0 mm socket (along the bottom edge between the `USB` Type-C connector and the MIPI-CSI `CAMERA` ribbon).

| Property | Detail |
| :--- | :--- |
| **Connector** | 4-pin **JST SH 1.0 mm** pitch (labeled `I3C`, pin `1` marked on the right) |
| **ESP32-P4 GPIOs** | **`GPIO32`** (`I3CMST_SCL`) and **`GPIO33`** (`I3CMST_SDA`) — also routed to the 40-pin header (`GPIO32` = Col 13 Outer / Pin 26, `GPIO33` = Col 15 Inner / Pin 29) |
| **Internal I3C Pull-ups** | `GPIO32` and `GPIO33` are the hardware I3C pins supporting ESP32-P4 programmable internal pull-ups (`0.3 kΩ`, `0.6 kΩ`, `1.2 kΩ`, `2.4 kΩ`) when using `esp_driver_i3c` |
| **Conflicts with Wardrive Build** | **None.** Completely separate from display SPI (`GPIO2–5, 20–22`), touch/audio `I2C_NUM_0` (`GPIO7, 8, 23, 46`), microSD (`GPIO39–45`), C6 SDIO (`GPIO14–19, 54, 6`), and GPS `UART1` (`GPIO47–48`) |

### Pin-Order Verification Warning (Check Before Connecting Power!)

Standard Waveshare 4-pin SH 1.0 mm `I3C` (`J9`) / Qwiic pin ordering is:

| SH1.0 Pin | Typical Signal | ESP32-P4 Net |
| :---: | :--- | :--- |
| **1** | **`GND`** | Ground |
| **2** | **`3V3`** | 3.3 V supply |
| **3** | **`SDA`** | **`GPIO33`** |
| **4** | **`SCL`** | **`GPIO32`** |

> **Verify Pins 1 & 2 with a multimeter before applying power:** Different Waveshare revisions/docs sometimes swap `GND` and `3V3` between Pin 1 and Pin 2 on SH 1.0 connectors. With the board unpowered, set a multimeter to continuity mode and confirm which outer pin of the `I3C` socket beeps to a known `GND` pin on the 40-pin header, and which pin beeps to `3V3`. Likewise, confirm `Pin 3` beeps to `GPIO33` (Col 15 Inner) and `Pin 4` beeps to `GPIO32` (Col 13 Outer).

---

## 4. How to Connect XIAO ESP32-C5 to the P4 `I3C` Port

Choose one of three ways to run traffic over the two signal wires (`GPIO32` & `GPIO33`):

| Option | P4 Driver | C5 Role | Max Practical Speed | Clock Stretching Safe? | Best Use Case |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **A. High-Speed UART *(Recommended)*** | `UART_NUM_2` on `GPIO32`/`GPIO33` | Hardware `UART1` (`D6`/`D7`) | **921,600 – 2,000,000 bps** full-duplex | N/A (async UART) | **Best for wardriving:** C5 streams 5 GHz Wi-Fi & 802.15.4 frames asynchronously with zero polling overhead |
| **B. Dedicated Standard I2C** | `i2c_master` (`I2C_NUM_1`) on `GPIO32`/`GPIO33` | Hardware `I2C` slave (`D4`/`D5`) | **100 – 400 kHz** half-duplex | **Yes** | Command/response polling when you prefer an I2C register model isolated from `I2C_NUM_0` touch/audio |
| **C. Native `esp_driver_i3c` Legacy-I2C** | `i3c_master` on `GPIO32`/`GPIO33` | Hardware `I2C` slave (`D4`/`D5`) | **100 – 400 kHz** (Fm/Fm+) | **No** *(hard limit)* | Only if you want to share the `I3C` socket with real MIPI I3C sensors on the same bus |

*(Note: `UART_NUM_0` is console debug on `GPIO37`/`GPIO38`, and `UART_NUM_1` is reserved for GPS on `GPIO47`/`GPIO48` in `main/board_config.h`, leaving **`UART_NUM_2`** free for the C5.)*

---

### Option A (Recommended): High-Speed UART Over the `I3C` Port

Because `GPIO32` and `GPIO33` sit on the ESP32-P4 GPIO matrix, `UART_NUM_2` routes straight out the `I3C` JST connector with zero hardware conflicts and zero I2C pull-up or clock-stretching issues.

#### Wiring Table (Option A — UART)

| Waveshare P4 `I3C` Port | Function on P4 | → | XIAO ESP32-C5 Pin | Function on C5 |
| :--- | :--- | :---: | :--- | :--- |
| **`GND`** | Ground | ↔ | **`GND`** | Ground |
| **`3V3`** *(optional — see Section 5)* | 3.3 V power | → | **`3V3`** *(or power C5 `5V` from P4 `5V`)* | 3.3 V power |
| **`GPIO32`** (`I3C_SCL`) | `UART_NUM_2` **TX** | → | **`D7`** (`GPIO12`) | Hardware `UART` **RX** |
| **`GPIO33`** (`I3C_SDA`) | `UART_NUM_2` **RX** | ← | **`D6`** (`GPIO11`) | Hardware `UART` **TX** |

#### ESP32-P4 ESP-IDF v6.1 Snippet (Option A — `UART_NUM_2`)

```c
#include "driver/uart.h"
#include "driver/gpio.h"

#define C5_UART_NUM   UART_NUM_2
#define C5_PIN_TX     GPIO_NUM_32   /* P4 I3C SCL pin -> XIAO D7 (RX) */
#define C5_PIN_RX     GPIO_NUM_33   /* P4 I3C SDA pin <- XIAO D6 (TX) */
#define C5_UART_BAUD  921600

void c5_uart_init(void)
{
    const uart_config_t cfg = {
        .baud_rate = C5_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(C5_UART_NUM, 4096, 1024, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(C5_UART_NUM, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(C5_UART_NUM, C5_PIN_TX, C5_PIN_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}
```

---

### Option B: Standard Dedicated I2C (`I2C_NUM_1`)

If you want standard I2C master/slave communication without touching the board's shared `I2C_NUM_0` bus (`GPIO7`/`GPIO8` used by FT6336U touch and ES8311 audio), bind `I2C_NUM_1` to `GPIO32`/`GPIO33`.

#### Wiring Table (Option B & Option C — I2C / Legacy-I2C on I3C)

| Waveshare P4 `I3C` Port | Function on P4 | → | XIAO ESP32-C5 Pin | Function on C5 |
| :--- | :--- | :---: | :--- | :--- |
| **`GND`** | Ground | ↔ | **`GND`** | Ground |
| **`3V3`** *(optional — see Section 5)* | 3.3 V power | → | **`3V3`** | 3.3 V power |
| **`GPIO33`** (`I3C_SDA`) | `SDA` | ↔ | **`D4`** (`GPIO23`) | `I2C SDA` |
| **`GPIO32`** (`I3C_SCL`) | `SCL` | → | **`D5`** (`GPIO24`) | `I2C SCL` |

- Add `4.7 kΩ` external pull-up resistors from `SDA` and `SCL` to `3.3 V` for reliable `400 kHz` operation (the internal GPIO pull-ups alone are ~45 kΩ, too weak for fast edges over a cable).
- Standard `I2C_NUM_1` supports I2C slave clock stretching cleanly if the XIAO ESP32-C5 needs a few microseconds to prepare response bytes.

---

### Option C: Native ESP-IDF `esp_driver_i3c` Master in Legacy-I2C Mode

You can run the ESP32-P4's actual **I3C Master controller** (`esp_driver_i3c`, `REQUIRES esp_driver_i3c`) on `GPIO32`/`GPIO33` and attach the XIAO ESP32-C5 as a legacy I2C slave (`i3c_master_bus_add_i2c_device`).

> **Hard Requirement (`driver/i3c_master_i2c.h`):**
> `I3C bus can't handle I2C device which has CLOCK STRETCH feature.`
> When using `esp_driver_i3c`, the XIAO ESP32-C5 I2C slave **must not stretch SCL** — pre-load its TX FIFO ahead of master reads (or use an interrupt/ready GPIO) and keep transactions short.

#### ESP32-P4 ESP-IDF v6.1 Snippet (Option C — `esp_driver_i3c`)

*(Symbol names verified against ESP-IDF v6.1 `driver/i3c_master.h`, `driver/i3c_master_i2c.h`, and `hal/i3c_master_types.h`)*

```c
#include "driver/i3c_master.h"
#include "driver/i3c_master_i2c.h"
#include "driver/gpio.h"

#define P4_I3C_SCL_IO   GPIO_NUM_32
#define P4_I3C_SDA_IO   GPIO_NUM_33
#define XIAO_I2C_ADDR   0x55

void c5_i3c_legacy_i2c_init(void)
{
    i3c_master_bus_config_t bus_cfg = {
        .sda_io_num = P4_I3C_SDA_IO,
        .scl_io_num = P4_I3C_SCL_IO,
        .clock_source = I3C_MASTER_CLK_SRC_DEFAULT,
        .trans_queue_depth = 16,
        .i3c_scl_freq_hz_od = 400000,
        .i3c_scl_freq_hz_pp = 0,
        .i3c_scl_pp_duty_cycle = 0.5f,
        .i3c_scl_od_duty_cycle = 0.5f,
        .i3c_sda_od_hold_time_ns = 25,
        .internal_pullup_resistor_val = I3C_MASTER_INTERNAL_PULLUP_RESISTOR_2_4K,
    };

    i3c_master_bus_handle_t bus = NULL;
    ESP_ERROR_CHECK(i3c_new_master_bus(&bus_cfg, &bus));

    i3c_device_i2c_config_t dev_cfg = {
        .device_address = XIAO_I2C_ADDR,
        .scl_freq_hz = 400000,
    };

    i3c_master_i2c_device_handle_t c5_dev = NULL;
    ESP_ERROR_CHECK(i3c_master_bus_add_i2c_device(bus, &dev_cfg, &c5_dev));

    uint8_t cmd = 0x01;
    uint8_t rx[16] = {0};
    ESP_ERROR_CHECK(i3c_master_i2c_device_transmit_receive(c5_dev, &cmd, 1, rx, sizeof(rx), 100));
}
```

In your component `CMakeLists.txt`, add `esp_driver_i3c` to `REQUIRES`.

---

## 5. Power, Back-Powering & RF Safety Checklist

1. **Never power the XIAO via USB-C while `3V3` is connected to the P4:**
   If you plug a USB-C cable into the XIAO ESP32-C5 to flash it while its `3V3` pin is wired to the Waveshare P4's `3V3` rail, the two 3.3 V regulators will fight each other and can damage one or both boards. **Unplug the `I3C` JST cable (or omit the `3V3` wire) whenever flashing the XIAO over USB.**
2. **Mind 5 GHz Wi-Fi peak current (`300–450 mA` bursts):**
   Passive scanning draws ~80–120 mA, but active Wi-Fi TX probes/beacons on the ESP32-C5 can spike `300–450 mA`. Keep the JST SH 1.0 mm wires short (`≤ 10 cm`) and place a `100–220 µF` decoupling capacitor across `3V3`/`GND` near the XIAO — **or** leave the `I3C` socket's `3V3` pin unconnected and feed the XIAO's **`5V`** pin from the P4's **`5V`** header pin (Col 1 or Col 2 Outer, Red shroud) so the XIAO runs off its own onboard 3.3 V regulator.
3. **3.3 V logic everywhere:**
   Both the ESP32-P4 and ESP32-C5 use **3.3 V** GPIO logic — connect TX/RX or SDA/SCL directly with no level shifters.
4. **Attach the U.FL dual-band antenna first:**
   Never run Wi-Fi scans/TX on the XIAO ESP32-C5 without its external `2.4 / 5 GHz` antenna snapped onto the `U.FL` connector.
