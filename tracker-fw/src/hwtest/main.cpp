// Phase 0 hardware bring-up test.
// Tracker (Supreme): PMU rails, I2C scan, OLED, GNSS UART, BME280, QMI8658 WHO_AM_I, SX1262 ping (TX).
// Base (T-Beam 1.1): PMU rails, I2C scan, OLED, GNSS UART, SX1276 pong (RX + reply).
// Serial commands: 'g' toggle GNSS passthrough, 's' status, 'i' I2C rescan.
#include <Arduino.h>
#include <SPI.h>
#include <RadioLib.h>
#include <U8g2lib.h>
#include "board.h"

#if defined(BOARD_TBEAM_SUPREME)
#include <Adafruit_BME280.h>
static SPIClass radioSpi(FSPI);
static SPIClass sensSpi(HSPI);
static SX1262 radio = new Module(RADIO_CS, RADIO_DIO1, RADIO_RST, RADIO_BUSY, radioSpi);
static U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
static Adafruit_BME280 bme;
static bool bmeOk = false;
#else
static SPIClass radioSpi(VSPI);
static SX1276 radio = new Module(RADIO_CS, RADIO_DIO0, RADIO_RST, RADIO_DIO1, radioSpi);
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
#endif

static HardwareSerial& gnss = Serial1;
static bool radioOk = false, oledOk = false, passthrough = false;
static volatile bool rxFlag = false;
static uint32_t txCount = 0, rxCount = 0, lastTx = 0, lastStatus = 0;
static float lastRssi = 0, lastSnr = 0;
static String gnssLine, lastGga, gnssModel = "?";
static uint32_t gnssBytes = 0;

#define TOSTR_(x) #x
#define TOSTR(x) TOSTR_(x)
// Try common GNSS baud rates; for each, count bytes and look for NMEA '$' or UBX 0xB5 0x62 sync.
static uint32_t gnssBaudScan(Print& out) {
  static const uint32_t rates[] = {9600, 38400, 115200, 57600, 19200, 4800, 230400, 460800};
  uint32_t best = 0;
  out.println(F("GNSS baud scan (RX pin " TOSTR(GPS_RX) ", TX pin " TOSTR(GPS_TX) "):"));
  for (uint32_t r : rates) {
    gnss.end();
    gnss.begin(r, SERIAL_8N1, GPS_RX, GPS_TX);
    delay(50);
    while (gnss.available()) gnss.read();
    uint32_t n = 0, dollars = 0, ubx = 0, printable = 0; uint8_t prev = 0;
    uint32_t t = millis();
    while (millis() - t < 1500) {
      while (gnss.available()) {
        uint8_t c = gnss.read(); n++;
        if (c == '$') dollars++;
        if (prev == 0xB5 && c == 0x62) ubx++;
        if ((c >= 32 && c < 127) || c == '\r' || c == '\n') printable++;
        prev = c;
      }
      delay(2);
    }
    int pct = n ? (int)(100 * printable / n) : 0;
    out.printf("  %6lu baud: %5lu bytes, %3lu NMEA '$', %3lu UBX sync, %3d%% printable%s\n",
               (unsigned long)r, (unsigned long)n, (unsigned long)dollars, (unsigned long)ubx, pct,
               (dollars >= 2 && pct > 90) ? "  <== NMEA" : (ubx >= 1 ? "  <== UBX" : ""));
    if (!best && dollars >= 2 && pct > 90) best = r;
  }
  uint32_t use = best ? best : GPS_BAUD_DEFAULT;
  gnss.end();
  gnss.begin(use, SERIAL_8N1, GPS_RX, GPS_TX);
  out.printf("GNSS baud scan result: %s, using %lu\n", best ? "FOUND" : "NO DATA at any rate", (unsigned long)use);
  return best;
}

static void IRAM_ATTR onRadioIrq() { rxFlag = true; }

static int16_t radioBegin() {
  radioSpi.begin(RADIO_SCLK, RADIO_MISO, RADIO_MOSI, RADIO_CS);
  // RadioLib 8.x: config-struct API (frequency/bandwidth in Hz)
  ConfigLoRa_t cfg;
  cfg.frequency       = RADIOLIB_UNIT_MEGA_FLT(LORA_FREQ_MHZ);
  cfg.bandwidth       = RADIOLIB_UNIT_KILO_FLT(LORA_BW_KHZ);
  cfg.spreadingFactor = LORA_SF;
  cfg.codingRate      = LORA_CR;
  cfg.syncWord        = LORA_SYNC_WORD;
  cfg.power           = 10;          // hwtest: low power, boards are on the same desk
  cfg.preambleLength  = LORA_PREAMBLE;
#if defined(BOARD_TBEAM_SUPREME)
  radio.tcxoVoltage = RadioLibTCXOVoltage_t::Voltage1V8;
  int16_t st = radio.begin(cfg);
  if (st == RADIOLIB_ERR_NONE) {
    radio.setDio2AsRfSwitch(true);
    radio.setCurrentLimit(140);
  }
#else
  int16_t st = radio.begin(cfg);
#endif
  if (st == RADIOLIB_ERR_NONE) {
    radio.setCRC(true);
#if defined(BOARD_TBEAM_SUPREME)
    radio.setDio1Action(onRadioIrq);
#else
    radio.setDio0Action(onRadioIrq, RISING);
#endif
  }
  return st;
}

#if defined(BOARD_TBEAM_SUPREME)
static uint8_t qmiWhoAmI() {
  sensSpi.begin(SPI1_SCK, SPI1_MISO, SPI1_MOSI, IMU_CS);
  pinMode(IMU_CS, OUTPUT); digitalWrite(IMU_CS, HIGH);
  pinMode(SD_CS, OUTPUT);  digitalWrite(SD_CS, HIGH);   // keep SD deselected
  sensSpi.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
  digitalWrite(IMU_CS, LOW);
  sensSpi.transfer(0x80 | 0x00);   // read WHO_AM_I (reg 0x00), expect 0x05
  uint8_t v = sensSpi.transfer(0x00);
  digitalWrite(IMU_CS, HIGH);
  sensSpi.endTransaction();
  return v;
}
#endif

static String WiFi_mac() {
  uint8_t m[6]; esp_read_mac(m, ESP_MAC_WIFI_STA);
  char b[18]; snprintf(b, sizeof b, "%02x:%02x:%02x:%02x:%02x:%02x", m[0], m[1], m[2], m[3], m[4], m[5]);
  return b;
}

static void printStatus() {
  Serial.println(F("\n========== HWTEST STATUS =========="));
  Serial.printf("Board: %s  role: %s  fw built %s %s\n", BOARD_NAME,
#if defined(HWTEST_ROLE_TRACKER)
                "TRACKER(TX ping)",
#else
                "BASE(RX pong)",
#endif
                __DATE__, __TIME__);
  Serial.printf("Chip: %s rev%d  flash %uMB  MAC %s\n", ESP.getChipModel(), ESP.getChipRevision(),
                ESP.getFlashChipSize() / (1024 * 1024), WiFi_mac().c_str());
  board::printPowerRails(Serial);
  board::i2cScan(board::sensorBus(), "bus0", Serial);
#if defined(BOARD_TBEAM_SUPREME)
  board::i2cScan(Wire1, "bus1(PMU)", Serial);
  Serial.printf("BME280: %s", bmeOk ? "OK" : "not found");
  if (bmeOk) Serial.printf("  %.2f C  %.2f hPa  %.1f %%RH", bme.readTemperature(),
                           bme.readPressure() / 100.0f, bme.readHumidity());
  Serial.println();
  uint8_t who = qmiWhoAmI();
  Serial.printf("QMI8658 WHO_AM_I: 0x%02X %s\n", who, who == 0x05 ? "(OK)" : "(unexpected)");
#endif
  Serial.printf("OLED: %s\n", oledOk ? "OK" : "not found");
  Serial.printf("GNSS: %lu bytes rx, model hint: %s\n  last GGA: %s\n", (unsigned long)gnssBytes,
                gnssModel.c_str(), lastGga.length() ? lastGga.c_str() : "(none)");
  Serial.printf("Radio: %s  %.1f MHz SF%d BW%.0f CR4/%d sync 0x%02X  tx=%lu rx=%lu  last RSSI %.1f SNR %.1f\n",
                radioOk ? "OK" : "FAIL", LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ, LORA_CR, LORA_SYNC_WORD,
                (unsigned long)txCount, (unsigned long)rxCount, lastRssi, lastSnr);
  Serial.println(F("===================================\n"));
}

static void drawOled() {
  if (!oledOk) return;
  auto st = board::pmuStatus();
  oled.clearBuffer();
  oled.setFont(u8g2_font_6x10_tf);
  oled.drawStr(0, 10, BOARD_NAME);
#if defined(HWTEST_ROLE_TRACKER)
  oled.drawStr(0, 22, "HWTEST tracker TX");
#else
  oled.drawStr(0, 22, "HWTEST base RX");
#endif
  char l[32];
  snprintf(l, sizeof l, "tx %lu  rx %lu", (unsigned long)txCount, (unsigned long)rxCount); oled.drawStr(0, 34, l);
  snprintf(l, sizeof l, "RSSI %.0f SNR %.1f", lastRssi, lastSnr); oled.drawStr(0, 46, l);
  snprintf(l, sizeof l, "bat %umV gnss %luB", st.battMv, (unsigned long)gnssBytes); oled.drawStr(0, 58, l);
  oled.sendBuffer();
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 2000) delay(10);
  delay(300);
  Serial.println(F("\n\n### Rocket tracker HWTEST (Phase 0) ###"));

  bool pmu = board::beginPower();
  Serial.printf("PMU init: %s\n", pmu ? "OK" : "FAILED (rails may be off)");

  oledOk = oled.begin();
  drawOled();

#if defined(BOARD_TBEAM_SUPREME)
  bmeOk = bme.begin(0x77, &board::sensorBus()) || bme.begin(0x76, &board::sensorBus());
#endif

  gnss.begin(GPS_BAUD_DEFAULT, SERIAL_8N1, GPS_RX, GPS_TX);
  delay(800);
  gnssBaudScan(Serial);

  int16_t rs = radioBegin();
  radioOk = (rs == RADIOLIB_ERR_NONE);
  Serial.printf("Radio init: %s (code %d)\n", radioOk ? "OK" : "FAIL", rs);
#if defined(HWTEST_ROLE_BASE)
  if (radioOk) radio.startReceive();
#endif

  delay(1500);   // let GNSS spit some bytes
  printStatus();
  Serial.println(F("Commands: s=status  g=toggle GNSS passthrough  i=I2C rescan  b=GNSS baud scan"));
}

static void pollGnss() {
  while (gnss.available()) {
    char c = gnss.read();
    gnssBytes++;
    if (passthrough) Serial.write(c);
    if (c == '\n') {
      if (gnssLine.indexOf("GGA,") > 0) lastGga = gnssLine;
      if (gnssLine.startsWith("$GN")) gnssModel = "multi-GNSS (M10/L76K)";
      else if (gnssLine.startsWith("$GP") && gnssModel == "?") gnssModel = "GPS-only (u-blox 6?)";
      gnssLine = "";
    } else if (c != '\r' && gnssLine.length() < 120) gnssLine += c;
  }
}

void loop() {
  pollGnss();

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's') printStatus();
    if (c == 'g') { passthrough = !passthrough; Serial.printf("GNSS passthrough %s\n", passthrough ? "ON" : "OFF"); }
    if (c == 'i') { board::i2cScan(board::sensorBus(), "bus0", Serial); }
    if (c == 'b') { gnssBaudScan(Serial); }
  }

#if defined(HWTEST_ROLE_TRACKER)
  // TX a ping every 2 s, then listen up to 1 s for the pong
  if (radioOk && millis() - lastTx > 2000) {
    lastTx = millis();
    char msg[32];
    int n = snprintf(msg, sizeof msg, "PING %lu", (unsigned long)txCount);
    int16_t st = radio.transmit((uint8_t*)msg, n);
    if (st == RADIOLIB_ERR_NONE) {
      txCount++;
      Serial.printf("[TX] %s  airtime %.1f ms\n", msg, radio.getTimeOnAir(n) / 1000.0);
      rxFlag = false;
      radio.startReceive();
      uint32_t w = millis();
      while (!rxFlag && millis() - w < 1000) { pollGnss(); delay(2); }
      if (rxFlag) {
        uint8_t buf[64]; size_t len = radio.getPacketLength();
        if (radio.readData(buf, min(len, sizeof buf)) == RADIOLIB_ERR_NONE) {
          rxCount++; lastRssi = radio.getRSSI(); lastSnr = radio.getSNR();
          Serial.printf("[RX] %.*s  RSSI %.1f dBm  SNR %.1f dB\n", (int)len, buf, lastRssi, lastSnr);
        }
      } else Serial.println("[RX] no pong");
      radio.standby();
    } else Serial.printf("[TX] failed code %d\n", st);
    drawOled();
  }
#else
  // Base: RX, reply with PONG + RSSI
  if (radioOk && rxFlag) {
    rxFlag = false;
    uint8_t buf[64]; size_t len = radio.getPacketLength();
    int16_t st = radio.readData(buf, min(len, sizeof buf));
    if (st == RADIOLIB_ERR_NONE) {
      rxCount++; lastRssi = radio.getRSSI(); lastSnr = radio.getSNR();
      Serial.printf("[RX] %.*s  RSSI %.1f dBm  SNR %.1f dB  FreqErr %.0f Hz\n", (int)len, buf, lastRssi,
                    lastSnr, radio.getFrequencyError());
      char reply[48];
      int n = snprintf(reply, sizeof reply, "PONG rssi=%.0f snr=%.1f", lastRssi, lastSnr);
      delay(20);
      if (radio.transmit((uint8_t*)reply, n) == RADIOLIB_ERR_NONE) txCount++;
    } else Serial.printf("[RX] error %d\n", st);
    radio.startReceive();
    drawOled();
  }
#endif

  if (millis() - lastStatus > 15000) { lastStatus = millis(); printStatus(); drawOled(); }
}
