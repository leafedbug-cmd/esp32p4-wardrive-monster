#pragma once

/*
 * Pin map for the "wardrive monster" build on the Waveshare
 * ESP32-P4-WIFI6-DEV-KIT (ESP32-P4NRW32, rev 3.1 board).
 *
 * Only two things are bolted to the 40-pin header (P6) in this build: the
 * 4.0" ST7796S + FT6336U touch screen (Hosyond / LCDwiki MSP4022-style
 * module), and nothing else -- "no accessories other than the screen". All
 * Wi-Fi and BLE comes from the onboard ESP32-C6 over SDIO, and logging goes to
 * the microSD card wired to the P4's own SDMMC slot.
 *
 * Every GPIO number below is taken from the board schematic net labels, which
 * are unambiguous. The *physical* P6 pin positions are given in docs/WIRING.md
 * as an aid, but always match wires to the GPIO number printed on the board
 * silkscreen rather than counting header holes.
 *
 * Pins deliberately avoided because the board or the C6 link owns them:
 *   GPIO14-19  C6 SDIO (DAT0-3, CLK, CMD)      GPIO54  C6 CHIP_PU
 *   GPIO6      C6 IO2 control                   GPIO39-44 microSD (SDMMC slot0)
 *   GPIO45     microSD power gate               GPIO53  audio amplifier enable
 *   GPIO0      boot strap                       GPIO1   32.768 kHz RTC crystal
 *   GPIO24/25  USB1P1 pair                      GPIO26/27 nRF52840 UART3 link
 *   GPIO34-38  strapping / Ethernet TXD         GPIO28-31,49-52 Ethernet RMII
 */

#include "driver/gpio.h"

/* ------------------------------------------------------------------ *
 *  Shared I2C bus (board default). The onboard ES8311 codec (0x18) and
 *  the screen's FT6336U touch controller (0x38) live here together.
 * ------------------------------------------------------------------ */
#define BOARD_I2C_SDA        GPIO_NUM_7
#define BOARD_I2C_SCL        GPIO_NUM_8
#define BOARD_I2C_FREQ_HZ    400000
#define TOUCH_I2C_ADDR       0x38          /* FT6336U / FT5x06-compatible */

/* ------------------------------------------------------------------ *
 *  Display: ST7796S over 4-wire SPI. Uses the free "probe bank" GPIOs
 *  (GPIO2-5, GPIO20-23) that avoid every board-owned function.
 * ------------------------------------------------------------------ */
#define LCD_SPI_HOST         SPI2_HOST
#define LCD_PIN_SCK          GPIO_NUM_2    /* module: SCK  (pin 7)        */
#define LCD_PIN_MOSI         GPIO_NUM_3    /* module: SDI(MOSI) (pin 6)   */
#define LCD_PIN_MISO         GPIO_NUM_4    /* module: SDO(MISO) (pin 9)   */
#define LCD_PIN_CS           GPIO_NUM_5    /* module: LCD_CS (pin 3)      */
#define LCD_PIN_DC           GPIO_NUM_20   /* module: LCD_RS/DC (pin 5)   */
#define LCD_PIN_RST          GPIO_NUM_21   /* module: LCD_RST (pin 4)     */
#define LCD_PIN_BL           GPIO_NUM_22   /* module: LED backlight (pin 8) */

#define LCD_H_RES            320           /* portrait: 320 wide          */
#define LCD_V_RES            480           /* portrait: 480 tall          */
#define LCD_SPI_CLOCK_HZ     (40 * 1000 * 1000)
#define LCD_BL_ON_LEVEL      1

/* ------------------------------------------------------------------ *
 *  Touch: FT6336U over the shared I2C bus, plus two dedicated control
 *  lines. INT uses a spare probe-bank pin; RST uses a free header pin.
 * ------------------------------------------------------------------ */
#define TOUCH_PIN_INT        GPIO_NUM_23   /* module: CTP_INT (pin 13)    */
#define TOUCH_PIN_RST        GPIO_NUM_46   /* module: CTP_RST (pin 11)    */
/* module CTP_SCL (pin 10) -> BOARD_I2C_SCL ; CTP_SDA (pin 12) -> BOARD_I2C_SDA */

/* ------------------------------------------------------------------ *
 *  microSD on the P4's own SDMMC slot 0 (4-bit). The C6 radio sits on
 *  SDMMC slot 1, so the card and Wi-Fi coexist. Card power is gated by
 *  GPIO45. These pins are on the board, NOT on the P6 header.
 * ------------------------------------------------------------------ */
#define SD_PIN_CLK           GPIO_NUM_43
#define SD_PIN_CMD           GPIO_NUM_44
#define SD_PIN_D0            GPIO_NUM_39
#define SD_PIN_D1            GPIO_NUM_40
#define SD_PIN_D2            GPIO_NUM_41
#define SD_PIN_D3            GPIO_NUM_42
#define SD_PIN_PWR_EN        GPIO_NUM_45   /* drive high to power the card */
#define SD_MOUNT_POINT       "/sdcard"

/*
 * The screen module also carries its own microSD slot on its 14-pin header
 * (SD_CS = module pin 14). It is intentionally LEFT UNCONNECTED: this build
 * logs to the 32 GB card in the P4's onboard slot, not the screen's slot.
 */

/* ------------------------------------------------------------------ *
 *  GPS: a plain NMEA UART module (u-blox NEO-6M/7M/8M class, the same
 *  TinyGPS++-compatible receiver used in the earlier Bruce/P4 builds).
 *  Default output is 9600 baud NMEA-0183. Only RX is required to log
 *  fixes; TX is wired too so the module can be reconfigured if wanted.
 *  Uses the two free header pins GPIO47/48 on a spare UART.
 *
 *  Wiring:  GPS VCC -> 3V3   GPS GND -> GND
 *           GPS TX  -> P4 GPIO48 (UART RX, below)
 *           GPS RX  -> P4 GPIO47 (UART TX, below)
 * ------------------------------------------------------------------ */
#define GPS_UART_NUM         UART_NUM_1
#define GPS_PIN_RX           GPIO_NUM_48   /* P4 receives NMEA here (GPS TX) */
#define GPS_PIN_TX           GPIO_NUM_47   /* P4 sends here (GPS RX)         */
#define GPS_BAUD             9600

/* ------------------------------------------------------------------ *
 *  XIAO ESP32-C5 co-processor over UART2 on the P4's I3C port pins.
 *  Provides 5 GHz Wi-Fi 6 and IEEE 802.15.4 (Zigbee / Thread) scans.
 *
 *  Wiring:  P4 GPIO32 (I3C SCL / UART2 TX) -> XIAO D7 (GPIO12 RX)
 *           P4 GPIO33 (I3C SDA / UART2 RX) <- XIAO D6 (GPIO11 TX)
 * ------------------------------------------------------------------ */
#define C5_UART_NUM          UART_NUM_2
#define C5_PIN_TX            GPIO_NUM_32   /* P4 I3C SCL -> XIAO D7 (RX)     */
#define C5_PIN_RX            GPIO_NUM_33   /* P4 I3C SDA <- XIAO D6 (TX)     */
#define C5_UART_BAUD         921600

/* ------------------------------------------------------------------ *
 *  Pro Micro nRF52840 (nice!nano) BLE 5.0 co-processor over UART3.
 *  Provides Dual-PHY (1M + Coded Long-Range) and 255B Extended Adv.
 *
 *  Wiring:  Pro Micro TXO (P0.06) -> P4 GPIO26 (P6 pin 31 / HAT Q20)
 *           Pro Micro 017 (P0.17) <- P4 GPIO27 (P6 pin 38 / HAT R23)
 *           Pro Micro GND         -> P4 GND
 * ------------------------------------------------------------------ */
#define NRF_UART_NUM         UART_NUM_3
#define NRF_PIN_RX           GPIO_NUM_26   /* P6 pin 31 (Q20) <- Pro Micro TXO */
#define NRF_PIN_TX           GPIO_NUM_27   /* P6 pin 38 (R23) -> Pro Micro 017 */
#define NRF_UART_BAUD        115200
