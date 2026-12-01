// Phase 0 bring-up test for the WisBlock tracker (RAK4631 + RAK19007).
// Slot layout: A = RAK12500 GNSS (UART1 @9600, WB_IO2 = reset/3V3_S), C = RAK1902 LPS22HB, D = RAK12033 IIM-42652.
// Checks: 3V3_S rail + I2C bus recovery, I2C scan, LPS22HB, IIM-42652, ZOE-M8Q over UBX (lib/ubx), SX1262 ping.
// Serial commands: s status | i I2C scan | g raw GNSS passthrough | t LoRa ping | v GNSS version + dyn model
//                  F GNSS factory reset (then reconfigure)
// GNSS notes: the M8 (ROM CORE 3.01) ignores CFG-VALGET, so SparkFun GNSS v3 never connects -> lib/ubx.
//             Talk only at 9600: >100 framing errors latch "UART RX disabled" until a power cycle.
#include <Arduino.h>
#include <initializer_list>
#include <SPI.h>
#include <Wire.h>
#include <RadioLib.h>
#include "board.h"
#include "ubx_port.h"

// The SX1262 has its own SPI pins (43/45/44); the default SPI object is the IO-slot bus (3/29/30).
static SPIClass loraSpi(NRF_SPIM2, RADIO_MISO, RADIO_SCLK, RADIO_MOSI);
static SX1262 radio = new Module(RADIO_CS, RADIO_DIO1, RADIO_RST, RADIO_BUSY, loraSpi);
static ubx::Port gnss;
static bool radioOk = false, passthrough = false, baroOk = false, imuOk = false, gnssOk = false;
static uint8_t baroAddr = 0, imuAddr = 0, gnssFail = 0xFF, gnssDyn = 0xFF;
static uint32_t txCount = 0, lastStatus = 0;
static char gnssVer[31] = "?";

// ---------- small I2C register helpers ----------
static bool rd(uint8_t addr, uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(addr); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, (uint8_t)n) != n) return false;
  for (size_t i = 0; i < n; i++) buf[i] = Wire.read();
  return true;
}
static bool wr(uint8_t addr, uint8_t reg, uint8_t v) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(v); return Wire.endTransmission() == 0;
}

// ---------- LPS22HB (RAK1902) ----------
static void baroInit() {
  for (uint8_t a : {0x5C, 0x5D}) {
    uint8_t who = 0;
    if (rd(a, 0x0F, &who, 1)) {
      Serial.printf("BARO  LPS22HB @0x%02X WHO_AM_I=0x%02X %s\n", a, who, who == 0xB1 ? "OK" : "(expected 0xB1)");
      if (who == 0xB1) { baroAddr = a; baroOk = true; wr(a, 0x10, 0x30 | 0x02); }  // CTRL1: ODR 25 Hz, BDU
      return;
    }
  }
  Serial.println("BARO  LPS22HB: not found at 0x5C/0x5D");
}
static bool baroRead(float& hPa, float& tC) {
  if (!baroOk) return false;
  uint8_t b[5];
  if (!rd(baroAddr, 0x28, b, 5)) return false;
  int32_t p = (int32_t)((uint32_t)b[2] << 16 | (uint32_t)b[1] << 8 | b[0]);
  if (p & 0x800000) p |= 0xFF000000;
  hPa = p / 4096.0f;
  tC = (int16_t)(b[4] << 8 | b[3]) / 100.0f;
  return true;
}

// ---------- IIM-42652 (RAK12033) ----------
static void imuInit() {
  for (uint8_t a : {0x68, 0x69}) {
    uint8_t who = 0;
    if (rd(a, 0x75, &who, 1)) {
      Serial.printf("IMU   IIM-42652 @0x%02X WHO_AM_I=0x%02X %s\n", a, who, who == 0x6F ? "OK" : "(expected 0x6F)");
      imuAddr = a; imuOk = (who == 0x6F);
      if (imuOk) {
        wr(a, 0x76, 0x00);          // REG_BANK_SEL = 0
        wr(a, 0x4F, 0x06);          // GYRO_CONFIG0: ±2000 dps, 1 kHz
        wr(a, 0x50, 0x06);          // ACCEL_CONFIG0: ±16 g, 1 kHz
        wr(a, 0x4E, 0x0F);          // PWR_MGMT0: gyro + accel low-noise mode
        delay(50);
      }
      return;
    }
  }
  Serial.println("IMU   IIM-42652: not found at 0x68/0x69");
}
static bool imuRead(float a[3], float g[3], float& tC) {
  if (!imuOk) return false;
  uint8_t b[14];
  if (!rd(imuAddr, 0x1D, b, 14)) return false;   // TEMP_DATA1 .. GYRO_DATA_Z0
  auto s16 = [&](int i) { return (int16_t)(b[i] << 8 | b[i + 1]); };
  tC = s16(0) / 132.48f + 25.0f;
  for (int i = 0; i < 3; i++) { a[i] = s16(2 + 2 * i) / 2048.0f; g[i] = s16(8 + 2 * i) / 16.4f; }
  return true;
}

// ---------- GNSS (RAK12500, UART1 @9600, UBX) ----------
static void gnssSetup() {
  Serial1.begin(9600); delay(50);
  gnss.begin(Serial1);
  // The M8 can take a few seconds after a 3V3_S/reset power-up before it answers UBX polls.
  for (int i = 0; i < 6 && !(gnssOk = gnss.version(gnssVer)); i++) delay(500);
  if (!gnssOk) { Serial.println("GNSS  no UBX reply on UART1 @9600"); return; }
  gnssFail = ubx::setupTracker(gnss, 8, 2);          // UBX-only out, NAV-PVT 2 Hz, airborne <4g
  gnssDyn = gnss.dynModel();
  Serial.printf("GNSS  ZOE-M8Q '%s'  setup %s (mask 0x%X)  dyn model %u%s\n", gnssVer, gnssFail ? "PARTIAL" : "OK", gnssFail,
                gnssDyn, gnssDyn == 8 ? " = airborne<4g" : "");
}
static void gnssFactoryReset() {
  // CFG-CFG: clear + load defaults on BBR|Flash|EEPROM|SPI; then CFG-RST cold start, HW reset.
  const uint8_t cfg[13] = {0xFF, 0xFF, 0, 0, 0, 0, 0, 0, 0xFF, 0xFF, 0, 0, 0x17};
  bool ack = gnss.cfg(ubx::kIdCfg, cfg, sizeof cfg);
  const uint8_t rst[4] = {0xFF, 0xFF, 0x00, 0x00};
  gnss.send(ubx::kClsCfg, ubx::kIdRst, rst, sizeof rst);
  Serial.printf("GNSS  factory reset: CFG-CFG %s, cold restart sent; reconfiguring in 2 s\n", ack ? "ACK" : "no ACK");
  delay(2000);
  while (Serial1.available()) Serial1.read();
  gnssSetup();
  uint8_t sv[13];
  Serial.printf("GNSS  config saved to BBR/flash: %s\n", gnss.cfg(ubx::kIdCfg, sv, ubx::cfgSave(sv)) ? "ACK" : "NAK");
}

// ---------- radio ----------
static void radioInit() {
  loraSpi.begin();
  ConfigLoRa_t cfg;
  cfg.frequency = RADIOLIB_UNIT_MEGA_FLT(LORA_FREQ_MHZ);
  cfg.bandwidth = RADIOLIB_UNIT_KILO_FLT(LORA_BW_KHZ);
  cfg.spreadingFactor = LORA_SF; cfg.codingRate = LORA_CR; cfg.syncWord = LORA_SYNC_WORD;
  cfg.power = 10; cfg.preambleLength = LORA_PREAMBLE;
  radio.tcxoVoltage = RadioLibTCXOVoltage_t::Voltage1V8;
  int16_t e = radio.begin(cfg);
  radioOk = e == RADIOLIB_ERR_NONE;
  if (radioOk) { radio.setDio2AsRfSwitch(true); radio.setCurrentLimit(140); }
  Serial.printf("RADIO SX1262: %s (err %d)  %.1f MHz SF%d BW%.0f\n", radioOk ? "OK" : "FAIL", e, LORA_FREQ_MHZ, LORA_SF, LORA_BW_KHZ);
}
static void ping() {
  if (!radioOk) { Serial.println("RADIO not ready"); return; }
  char msg[32]; snprintf(msg, sizeof msg, "RAK-HWTEST %lu", (unsigned long)++txCount);
  int16_t e = radio.transmit(msg);
  Serial.printf("RADIO TX '%s' -> %s (err %d)\n", msg, e == RADIOLIB_ERR_NONE ? "OK" : "FAIL", e);
}

static void status() {
  float hPa, tb, a[3], g[3], ti;
  Serial.printf("--- status  up %lus  batt %.2f V ---\n", (unsigned long)(millis() / 1000), board::batteryVolts());
  if (baroRead(hPa, tb)) Serial.printf("BARO  %.2f hPa  %.2f C  (~%.0f m ISA)\n", hPa, tb, 44330.0f * (1.0f - powf(hPa / 1013.25f, 0.1903f)));
  else Serial.println("BARO  --");
  if (imuRead(a, g, ti)) Serial.printf("IMU   a=[%+.3f %+.3f %+.3f] g (|a|=%.3f)  g=[%+.1f %+.1f %+.1f] dps  %.1f C\n",
                                       a[0], a[1], a[2], sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]), g[0], g[1], g[2], ti);
  else Serial.println("IMU   --");
  const auto& p = gnss.pvt();
  if (gnssOk)
    Serial.printf("GNSS  PVT n=%lu fix=%u ok=%d sv=%u  %.6f, %.6f  alt %.1f m  hAcc %.1f vAcc %.1f m  dyn %u  ck_err %lu\n",
                  (unsigned long)gnss.pvtCount(), p.fixType, p.gnssFixOk, p.numSv, p.latDeg, p.lonDeg, p.altMslM, p.hAccM, p.vAccM,
                  gnssDyn, (unsigned long)gnss.parser().badChecksums());
  else Serial.println("GNSS  --");
  Serial.printf("RADIO %s  tx=%lu\n", radioOk ? "OK" : "FAIL", (unsigned long)txCount);
}

void setup() {
  Serial.begin(115200);
  uint32_t t0 = millis();
  pinMode(LED_BLUE, OUTPUT); digitalWrite(LED_BLUE, HIGH);   // blue = in setup()
  while (!Serial && millis() - t0 < 15000) delay(10);
  delay(500);
  Serial.println("\n### WisBlock tracker HW test (RAK4631 / RAK19007) ###");
  board::beginPower();                 // WB_IO2 HIGH -> 3V3_S on (also holds slot-A GNSS out of reset)
  board::printPowerRails(Serial);
  board::i2cScan(Wire, "Wire (sensor slots)", Serial);
  baroInit();
  imuInit();
  gnssSetup();
  radioInit();
  ping();
  digitalWrite(LED_BLUE, LOW);
  Serial.println("cmds: s=status i=i2c g=gnss passthrough t=ping v=gnss version/dyn F=gnss factory reset");
}

void loop() {
  if (passthrough) { while (Serial1.available()) Serial.write(Serial1.read()); }
  else gnss.poll();
  if (millis() - lastStatus > 5000 && !passthrough) { lastStatus = millis(); status(); }
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 's') status();
    else if (c == 'i') board::i2cScan(Wire, "Wire", Serial);
    else if (c == 'g') { passthrough = !passthrough; Serial.printf("\npassthrough %s\n", passthrough ? "ON" : "OFF"); }
    else if (c == 't') ping();
    else if (c == 'v') { gnssOk = gnss.version(gnssVer); gnssDyn = gnss.dynModel(); Serial.printf("GNSS  '%s' dyn %u\n", gnssVer, gnssDyn); }
    else if (c == 'F') gnssFactoryReset();
  }
  digitalWrite(LED_GREEN, (millis() / 500) & 1);
}
