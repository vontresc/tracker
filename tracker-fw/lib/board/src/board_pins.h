// Board pin maps. Source: LilyGO LoRa-Series examples utilities.h (Nov 2026).
#pragma once

#if defined(BOARD_TBEAM_SUPREME)
// ---------------- LilyGO T-Beam Supreme (ESP32-S3) ----------------
#define BOARD_NAME          "T-Beam Supreme"
#define RADIO_IS_SX1262     1
#define RADIO_SCLK          12
#define RADIO_MISO          13
#define RADIO_MOSI          11
#define RADIO_CS            10
#define RADIO_RST           5
#define RADIO_DIO1          1
#define RADIO_BUSY          4
#define RADIO_TCXO_V        1.8f   // SX1262 TCXO via DIO3 (verify in hwtest)
#define RADIO_MAX_DBM       22

#define GPS_RX              9      // ESP32 RX  <- GNSS TX
#define GPS_TX              8      // ESP32 TX  -> GNSS RX
#define GPS_EN              7
#define GPS_PPS             6
#define GPS_BAUD_DEFAULT    9600

#define I2C0_SDA            17     // sensors + OLED
#define I2C0_SCL            18
#define I2C1_SDA            42     // PMU (AXP2101)
#define I2C1_SCL            41
#define PMU_IRQ             40

#define SPI1_MOSI           35     // IMU + SD
#define SPI1_SCK            36
#define SPI1_MISO           37
#define IMU_CS              34
#define IMU_INT             33
#define SD_CS               47
#define RTC_INT             14

#define BUTTON_PIN          0
#define OLED_IS_SH1106      1

#elif defined(BOARD_TBEAM_V11)
// ---------------- TTGO T-Beam v1.1 (ESP32) ----------------
#define BOARD_NAME          "T-Beam v1.1"
#define RADIO_IS_SX1276     1
#define RADIO_SCLK          5
#define RADIO_MISO          19
#define RADIO_MOSI          27
#define RADIO_CS            18
#define RADIO_RST           23
#define RADIO_DIO0          26
#define RADIO_DIO1          33
#define RADIO_DIO2          32
#define RADIO_MAX_DBM       20

#define GPS_RX              34
#define GPS_TX              12
#define GPS_BAUD_DEFAULT    9600

#define I2C0_SDA            21     // PMU + OLED share this bus
#define I2C0_SCL            22
#define PMU_IRQ             35

#define BUTTON_PIN          38
#define LED_PIN             4      // active LOW
#define OLED_IS_SSD1306     1

#elif defined(BOARD_RAK4631)
// ---------------- RAK4631 on RAK19007 (nRF52840 + SX1262) ----------------
// Pins from the RAK variant.h (variants/WisCore_RAK4631_Board) and the RAK4631 datasheet.
// Slots: A = RAK12500 GNSS (UART1; pin10 = WB_IO2 reset/3V3_S, pin12 = WB_IO1 PPS)
//        C = RAK1902 LPS22HB (I2C)   D = RAK12033 IIM-42652 (I2C; INT1 = WB_IO5)
#define BOARD_NAME          "RAK4631"
#define RADIO_IS_SX1262     1
#define RADIO_SCLK          43
#define RADIO_MISO          45
#define RADIO_MOSI          44
#define RADIO_CS            42
#define RADIO_RST           38
#define RADIO_DIO1          47
#define RADIO_BUSY          46
#define RADIO_POWER_EN      37     // SX1262 power enable (active high)
#define RADIO_TCXO_V        1.8f
#define RADIO_MAX_DBM       22

#define GPS_BAUD_DEFAULT    9600
#define GPS_PPS             WB_IO1 // slot A pin 12
#define SENSOR_RAIL_EN      WB_IO2 // 3V3_S enable; also RAK12500 RESET in slot A -> never pulse it
#define IMU_INT             WB_IO5 // slot D INT1
#define BATT_ADC_PIN        PIN_A0 // 1.5M/1M divider on VBAT (RAK19007)
#define BATT_ADC_MULT       (1.73f * 3.0f / 4096.0f)   // 12-bit, 3.0 V ref -> VBAT (RAK reference code)

#elif defined(BOARD_TECHO_PLUS)
// ---------------- LilyGO T-Echo Plus (nRF52840 + SX1262 + L76K + 1.54" e-paper) ----------------
// Pins from variants/LilyGO_T_Echo_Plus/variant.h (Meshtastic t-echo-plus variant).
#define BOARD_NAME          "T-Echo Plus"
#define RADIO_IS_SX1262     1
#define RADIO_SCLK          PIN_SPI_SCK     // 19
#define RADIO_MISO          PIN_SPI_MISO    // 23
#define RADIO_MOSI          PIN_SPI_MOSI    // 22
#define RADIO_CS            (0 + 24)
#define RADIO_RST           (0 + 25)
#define RADIO_DIO1          (0 + 20)
#define RADIO_BUSY          (0 + 17)
#define RADIO_TCXO_V        1.8f            // DIO3 TCXO (RadioLib falls back to XTAL if absent)
#define RADIO_MAX_DBM       22

#define GPS_BAUD_DEFAULT    9600            // L76K, NMEA
#define GPS_PPS             (32 + 4)
#define GPS_STANDBY         (32 + 2)        // HIGH = awake
#define GPS_REINIT          (32 + 5)        // LOW = reset

#define EPD_CS              (0 + 30)
#define EPD_DC              (0 + 28)
#define EPD_RST             (0 + 2)
#define EPD_BUSY            (0 + 3)
#define EPD_BL              (32 + 11)       // front light, HIGH = on

#define BUTTON_PIN          PIN_BUTTON1     // P1.10, active LOW
#define BUTTON2_PIN         PIN_BUTTON2     // P0.18 side key, active LOW
#define TOUCH_PIN           PIN_BUTTON_TOUCH// P0.11 touch pad, active LOW
#define BUZZER_PIN          PIN_BUZZER
#define BATT_ADC_PIN        PIN_A0
#define BATT_ADC_MULT       (2.0f * 3.0f / 4096.0f)   // 1:2 divider, 12-bit, 3.0 V ref

#else
#error "Define BOARD_TBEAM_SUPREME, BOARD_TBEAM_V11, BOARD_RAK4631 or BOARD_TECHO_PLUS"
#endif
