#ifndef _CONFIG_H_
#define _CONFIG_H_

// PIN config for Lilygo ESP32 CAN RS485
#define PIN_5V_EN 16

#define CAN_TX_PIN 26
#define CAN_RX_PIN 27
#define CAN_SE_PIN 23

#define RS485_EN_PIN 17 // /RE
#define RS485_TX_PIN 22 //
#define RS485_RX_PIN 21 //
#define RS485_SE_PIN 19 // /SHDN

#define SD_MISO_PIN 2
#define SD_MOSI_PIN 15
#define SD_SCLK_PIN 14
#define SD_CS_PIN 13

#define WS2812_PIN 4

// GPIOs for the VE.Bus control lines (free pins on the LilyGo T-CAN485).
// Each GPIO drives a MOSFET (e.g. BSS123, 10k gate pull-down) whose drain
// pulls the line to VE.Bus GND through 100 Ohm.
#define VEBUS_PD_PIN 32   // RJ45 pin 7 panel detect
#define VEBUS_STB_PIN 33  // RJ45 pin 6 standby

#endif