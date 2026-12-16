# 50×70mm Perfboard HAT Build Guide

Solderable shield layout for the `50×70 mm` (`A`–`R` × `01`–`24`) perfboard carrying the **4.0" ST7796S + FT6336U display (`MSP4031`)**, **Seeed Studio XIAO ESP32-C5**, and **optional NMEA GPS**, plugging straight onto the Waveshare **ESP32-P4-WIFI6-DEV-KIT (`Rev1.2`)** `P6` header.

See [docs/WIRING.md](WIRING.md) and [main/board_config.h](../main/board_config.h) for the underlying signal mapping.

> **Important Physical Checks Before Soldering:**
> 1. **Keying `Q4` & `R4` (`2×21` Socket vs `2×20` P4 Header):** If your underside female header in Columns `Q`/`R` is `2×21` (`PCB Rows 04–24`), align `P6` to **`PCB Rows 05–24`** (flush at the bottom edge so the HAT clears the `PoE` header and tall RJ45 Ethernet jack) and **plug both holes at `Q4` and `R4`** so the HAT physically cannot shift by 1 row.
> 2. **Follow PCB-Stamped Row Numbers (`01–24`):** Count using the row numbers printed on the perfboard PCB right beside Column `A` (`1`–`24`), not SMD oval pads at the top/bottom edges.
> 3. **No Separate `I3C` Cable Needed:** Both `I3C`/UART2 GPIOs (`GPIO32` at `R17`, `GPIO33` at `Q19`) are already present on `P6`.

---

## 1. Component Socket Locations (Top Component View, `A`–`R` Left-to-Right)

- **P4 `P6` Female Socket (Underside):** `Q4..R24` (`Q4`/`R4` **key-plugged**; active P4 pins = `Q5..Q24` inner row, `R5..R24` outer edge row).
- **4.0" Display (`MSP4031` `1×14` Female Header):** `B5..B18` (`B5` = Pin 1 `VCC`, `B18` = Pin 14 `SD_CS`).
- **XIAO ESP32-C5 (Two `1×7` Female Headers, `0.6"` / `15.24 mm` apart):** Left `F2..F8` (`D0`–`D6`), Right `L2..L8` (`5V`, `GND`, `3V3`, `D10`–`D7`), USB-C facing up off `Row 01`.
- **`5V` Flash-Isolation Jumper (`1×2` Male Header + Shunt):** `M2–N2` (`L2` bridges to `M2`, `N2` wires to `R5`). Remove the shunt before plugging USB-C into the XIAO C5 to flash.
- **NMEA GPS (`1×4` Header, optional):** `G20..G23` (`G20=VCC`, `G21=GND`, `G22=TX`, `G23=RX`).

---

## 2. Point-to-Point Netlist

### Power & Ground
| From Pad | To Pad | Signal | Notes |
| :--- | :--- | :--- | :--- |
| `L2` (XIAO `5V`) | `M2` | `C5_5V_SW` | Bridge directly under board |
| `N2` (Shunt) | `R5` (P4 `5V`) | `5V` | XIAO 5V supply through removable shunt |
| `Q5` (P4 `3V3`) | `B5` (Display `VCC`) | `3V3` | Keeps `CTP_SDA`/`CTP_SCL` 3.3V-safe |
| `Q13` (P4 `3V3`) | `G20` (GPS `VCC`) | `3V3` | GPS 3.3V supply |
| `R7` (P4 `GND`) | `B6` (Display `GND`) | `GND` | Display ground |
| `Q9` (P4 `GND`) | `L3` (XIAO `GND`) | `GND` | XIAO ground |
| `R21` (P4 `GND`) | `G21` (GPS `GND`) | `GND` | GPS ground |

### Display (`B7..B17`, Leave `B18` `SD_CS` Open)
| Display Pad | Pin / Signal | P4 Pad | P4 GPIO |
| :--- | :--- | :--- | :--- |
| `B7` | 3 `LCD_CS` | `R12` | `GPIO5` |
| `B8` | 4 `LCD_RST` | `Q10` | `GPIO21` |
| `B9` | 5 `LCD_RS` (DC) | `Q11` | `GPIO20` |
| `B10` | 6 `SDI(MOSI)` | `Q14` | `GPIO3` |
| `B11` | 7 `SCK` | `Q15` | `GPIO2` |
| `B12` | 8 `LED` (BL) | `R10` | `GPIO22` |
| `B13` | 9 `SDO(MISO)` | `R13` | `GPIO4` |
| `B14` | 10 `CTP_SCL` | `Q7` | `GPIO8` |
| `B15` | 11 `CTP_RST` | `R22` | `GPIO46` |
| `B16` | 12 `CTP_SDA` | `Q6` | `GPIO7` |
| `B17` | 13 `CTP_INT` | `Q8` | `GPIO23` |

### XIAO ESP32-C5 (`UART2` @ `921600`) & GPS (`UART1` @ `9600`)
| Component Pad | Signal | P4 Pad | P4 GPIO |
| :--- | :--- | :--- | :--- |
| `F8` (XIAO `D6 TX`) | `C5_TX -> P4_RX` | `Q19` | `GPIO33` |
| `L8` (XIAO `D7 RX`) | `P4_TX -> C5_RX` | `R17` | `GPIO32` |
| `G22` (GPS `TX`) | `GPS_TX -> P4_RX` | `Q21` | `GPIO48` |
| `G23` (GPS `RX`) | `P4_TX -> GPS_RX` | `Q23` | `GPIO47` |

---

## 3. Full `Q`/`R` Header Pinout (`PCB Rows 04–24`)

| PCB Row | `Q` (Inner / Odd P4 Pin) | `R` (Outer Edge / Even P4 Pin) |
| :---: | :--- | :--- |
| **04** | **KEY PLUG** | **KEY PLUG** |
| **05** | `3V3` → `B5` | `5V` → `N2` |
| **06** | `GPIO7` (`SDA`) ← `B16` | `5V` (spare) |
| **07** | `GPIO8` (`SCL`) ← `B14` | `GND` → `B6` |
| **08** | `GPIO23` (`CTP_INT`) ← `B17` | `TXD` (`GPIO37`, do not use) |
| **09** | `GND` → `L3` | `RXD` (`GPIO38`, do not use) |
| **10** | `GPIO21` (`LCD_RST`) ← `B8` | `GPIO22` (`BL`) ← `B12` |
| **11** | `GPIO20` (`LCD_RS`) ← `B9` | `GND` |
| **12** | `GPIO6` (C6 IO2, do not use) | `GPIO5` (`LCD_CS`) ← `B7` |
| **13** | `3V3` → `G20` | `GPIO4` (`MISO`) ← `B13` |
| **14** | `GPIO3` (`MOSI`) ← `B10` | `GND` |
| **15** | `GPIO2` (`SCK`) ← `B11` | `GPIO1` (RTC, do not use) |
| **16** | `GPIO0` (BOOT, do not use) | `GPIO36` (ETH, do not use) |
| **17** | `GND` | `GPIO32` (C5 RX) → `L8` |
| **18** | `GPIO24` (USB, do not use) | `GPIO25` (USB, do not use) |
| **19** | `GPIO33` (C5 TX) ← `F8` | `GND` |
| **20** | `GPIO26` (USB, do not use) | `GPIO54` (C6 EN, do not use) |
| **21** | `GPIO48` (GPS RX) ← `G22` | `GND` → `G21` |
| **22** | `GPIO53` (Audio PA, do not use) | `GPIO46` (`CTP_RST`) ← `B15` |
| **23** | `GPIO47` (GPS TX) → `G23` | `GPIO27` (USB, do not use) |
| **24** | `GND` | `GPIO45` (SD PWR, do not use) |
