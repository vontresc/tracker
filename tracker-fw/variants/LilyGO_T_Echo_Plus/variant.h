/*
  Copyright (c) 2014-2015 Arduino LLC.  All right reserved.
  Copyright (c) 2016 Sandeep Mistry All right reserved.
  Copyright (c) 2018, Adafruit Industries (adafruit.com)

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.
  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
  See the GNU Lesser General Public License for more details.
  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/

#define _VARIANT_RAK4630_
// LilyGO T-Echo Plus (nRF52840 + SX1262 + L76K + 1.54" 200x200 e-paper GDEY0154D67).
// Pin map from Meshtastic variants/nrf52840/t-echo-plus/variant.h (Dec 2026), cross-checked against the
// original T-Echo. Arduino pin numbers = nRF GPIO numbers (P0.x = x, P1.x = 32 + x).
#ifndef _VARIANT_TECHO_PLUS_
#define _VARIANT_TECHO_PLUS_

#define VARIANT_MCK (64000000ul)
#define USE_LFXO

#include "WVariant.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PINS_COUNT (48)
#define NUM_DIGITAL_PINS (48)
#define NUM_ANALOG_INPUTS (1)
#define NUM_ANALOG_OUTPUTS (0)

// LEDs (active LOW)
#define PIN_LED1 (0 + 14)
#define PIN_LED2 (0 + 15)
#define PIN_LED3 (0 + 13)
#define LED_BLUE PIN_LED1
#define LED_GREEN PIN_LED2
#define LED_RED PIN_LED3
#define LED_BUILTIN LED_GREEN
#define LED_CONN LED_BLUE
#define LED_STATE_ON 0

// Buttons (active LOW, need pull-up). BUTTON2 is the side key silk-screened RST but wired to a GPIO.
#define PIN_BUTTON1 (32 + 10)
#define PIN_BUTTON2 (0 + 18)
#define PIN_BUTTON_TOUCH (0 + 11)   // capacitive pad above the screen

// Analog
#define PIN_A0 (4)                 // VBAT through 1:2 divider
static const uint8_t A0 = PIN_A0;
#define ADC_RESOLUTION 14
#define PIN_AREF (2)
#define PIN_NFC1 (9)
#define PIN_NFC2 (10)
static const uint8_t AREF = PIN_AREF;

// Power
#define PIN_POWER_EN (0 + 12)
#define PIN_BUZZER (0 + 6)
#define PIN_DRV_EN (0 + 8)          // DRV2605 haptic enable

// Serial1 = L76K GNSS
#define PIN_SERIAL1_RX (32 + 9)
#define PIN_SERIAL1_TX (32 + 8)

// SPI  = SX1262, SPI1 = e-paper
#define SPI_INTERFACES_COUNT 2
#define PIN_SPI_MISO (0 + 23)
#define PIN_SPI_MOSI (0 + 22)
#define PIN_SPI_SCK (0 + 19)
#define PIN_SPI1_MISO (32 + 7)      // not connected; kept off the QSPI pins
#define PIN_SPI1_MOSI (0 + 29)
#define PIN_SPI1_SCK (0 + 31)
static const uint8_t SS = (0 + 24);
static const uint8_t MOSI = PIN_SPI_MOSI;
static const uint8_t MISO = PIN_SPI_MISO;
static const uint8_t SCK = PIN_SPI_SCK;

// I2C (BHI260AP IMU, PCF8563 RTC, DRV2605)
#define WIRE_INTERFACES_COUNT 1
#define PIN_WIRE_SDA (0 + 26)
#define PIN_WIRE_SCL (0 + 27)

// QSPI flash MX25R1635F (unused by this firmware)
#define PIN_QSPI_SCK (32 + 14)
#define PIN_QSPI_CS (32 + 15)
#define PIN_QSPI_IO0 (32 + 12)
#define PIN_QSPI_IO1 (32 + 13)
#define PIN_QSPI_IO2 (0 + 7)
#define PIN_QSPI_IO3 (0 + 5)
#define EXTERNAL_FLASH_DEVICES MX25R1635F
#define EXTERNAL_FLASH_USE_QSPI

#ifdef __cplusplus
}
#endif
#endif
