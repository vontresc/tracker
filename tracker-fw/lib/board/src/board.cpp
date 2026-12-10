#include "board.h"
#if !defined(ARDUINO_ARCH_NRF52)
#include <XPowersLib.h>
#endif

namespace board {

#if defined(BOARD_RAK4631)
// ---------------- RAK4631 / RAK19007: no PMU. 3V3_S via WB_IO2, battery via ADC divider ----------------
TwoWire& sensorBus() { return Wire; }

// Free an I2C bus left mid-transfer (a slave holding SDA low, e.g. the ZOE-M8Q after an MCU reset):
// clock SCL until SDA is released, then send a STOP. Returns the SDA level afterwards (1 = free).
static int i2cRecover(uint8_t sda, uint8_t scl) {
  pinMode(sda, INPUT_PULLUP); pinMode(scl, INPUT_PULLUP); delayMicroseconds(10);
  for (int i = 0; i < 18 && digitalRead(sda) == LOW; i++) {
    pinMode(scl, OUTPUT); digitalWrite(scl, LOW); delayMicroseconds(5);
    pinMode(scl, INPUT_PULLUP); delayMicroseconds(5);
  }
  pinMode(sda, OUTPUT); digitalWrite(sda, LOW); delayMicroseconds(5);   // STOP: SDA low->high while SCL high
  pinMode(sda, INPUT_PULLUP); delayMicroseconds(5);
  return digitalRead(sda);
}
int i2cSdaBefore = -1, i2cSdaAfter = -1;

static bool usbPowered() { return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0; }

bool beginPower() {
  // WB_IO2 switches the 3V3_S sensor rail. In slot A it is also the RAK12500 RESET line (active low),
  // so HIGH = rail on + GNSS running. Set it once and never toggle it (MeshCore #2222).
  pinMode(SENSOR_RAIL_EN, OUTPUT);
  digitalWrite(SENSOR_RAIL_EN, HIGH);
  pinMode(RADIO_POWER_EN, OUTPUT);
  digitalWrite(RADIO_POWER_EN, HIGH);
  pinMode(LED_GREEN, OUTPUT); pinMode(LED_BLUE, OUTPUT);
  analogReference(AR_INTERNAL_3_0);
  analogReadResolution(12);
  delay(300);                              // let GNSS + sensors come up on 3V3_S
  pinMode(WB_I2C1_SDA, INPUT_PULLUP); i2cSdaBefore = digitalRead(WB_I2C1_SDA);
  i2cSdaAfter = i2cRecover(WB_I2C1_SDA, WB_I2C1_SCL);
  Wire.begin();
  Wire.setClock(400000);
  return true;
}

float batteryVolts() {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(BATT_ADC_PIN);
  return (sum / 8.0f) * BATT_ADC_MULT;
}

PmuStatus pmuStatus() {
  PmuStatus st;
  st.found = true;
  st.model = "RAK19007";
  st.battMv = (uint16_t)(batteryVolts() * 1000.0f);
  st.vbusMv = usbPowered() ? 5000 : 0;
  st.batteryPresent = st.battMv > 2500;
  st.charging = usbPowered() && st.battMv > 2500 && st.battMv < 4150;   // TP4054 status pin isn't routed
  return st;
}

void printPowerRails(Print& out) {
  auto st = pmuStatus();
  out.print("I2C SDA idle before/after recovery: "); out.print(i2cSdaBefore); out.print("/"); out.println(i2cSdaAfter);
  out.print("POWER RAK19007: 3V3_S (WB_IO2) ON  batt=");
  out.print(st.battMv); out.print("mV  usb="); out.println(st.vbusMv ? "yes" : "no");
}

void configurePowerKey(Print&) {}
int  pollPowerKey() { return 0; }
void powerOff() {}
void printPowerKey(Print& out) { out.println("power key: none (RAK19007 has no PMU)"); }

#elif defined(BOARD_TECHO_PLUS)
// ---------------- LilyGO T-Echo Plus: no PMU. P0.12 = peripheral rail, battery via 1:2 ADC divider ----------------
TwoWire& sensorBus() { return Wire; }
static bool usbPowered() { return (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) != 0; }

bool beginPower() {
  pinMode(PIN_POWER_EN, OUTPUT); digitalWrite(PIN_POWER_EN, HIGH);   // already set in initVariant()
  pinMode(EPD_BL, OUTPUT); digitalWrite(EPD_BL, LOW);                // front light off
  pinMode(GPS_REINIT, OUTPUT); digitalWrite(GPS_REINIT, HIGH);       // not in reset
  pinMode(GPS_STANDBY, OUTPUT); digitalWrite(GPS_STANDBY, HIGH);     // awake
  pinMode(BUZZER_PIN, OUTPUT); digitalWrite(BUZZER_PIN, LOW);
  pinMode(PIN_DRV_EN, OUTPUT); digitalWrite(PIN_DRV_EN, LOW);        // haptic driver off
  pinMode(LED_RED, OUTPUT); pinMode(LED_GREEN, OUTPUT); pinMode(LED_BLUE, OUTPUT);
  ledOff(LED_RED); ledOff(LED_GREEN); ledOff(LED_BLUE);
  analogReference(AR_INTERNAL_3_0);
  analogReadResolution(12);
  delay(100);
  Wire.begin();
  return true;
}

float batteryVolts() {
  uint32_t sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(BATT_ADC_PIN);
  return (sum / 8.0f) * BATT_ADC_MULT;
}

PmuStatus pmuStatus() {
  PmuStatus st;
  st.found = true;
  st.model = "T-Echo";
  st.battMv = (uint16_t)(batteryVolts() * 1000.0f);
  st.vbusMv = usbPowered() ? 5000 : 0;
  st.batteryPresent = st.battMv > 2500;
  st.charging = usbPowered() && st.battMv > 2500 && st.battMv < 4150;
  return st;
}

void printPowerRails(Print& out) {
  auto st = pmuStatus();
  out.print("POWER T-Echo Plus: rail P0.12 ON  batt="); out.print(st.battMv);
  out.print("mV  usb="); out.println(st.vbusMv ? "yes" : "no");
}

void configurePowerKey(Print&) {}
int  pollPowerKey() { return 0; }
// System OFF: rail down, wake on BUTTON1 (active low). Draws a few uA; a press reboots the firmware.
void powerOff() {
  digitalWrite(EPD_BL, LOW);
  digitalWrite(GPS_STANDBY, LOW);
  digitalWrite(PIN_POWER_EN, LOW);
  ledOff(LED_RED); ledOff(LED_GREEN); ledOff(LED_BLUE);
  // Wake is "BUTTON1 low": entering System OFF while it is still held would wake straight back up.
  for (uint32_t t0 = millis(); digitalRead(BUTTON_PIN) == LOW && millis() - t0 < 15000;) delay(10);
  delay(50);
  systemOff(BUTTON_PIN, LOW);
}
void printPowerKey(Print& out) { out.println("power key: hold BUTTON1 (no PMU)"); }

#else  // ---------------- T-Beams (AXP PMU) ----------------
static XPowersLibInterface* s_pmu = nullptr;

TwoWire& sensorBus() { return Wire; }
float batteryVolts() { return s_pmu ? s_pmu->getBattVoltage() / 1000.0f : 0; }


bool beginPower() {
#if defined(BOARD_TBEAM_SUPREME)
  Wire1.begin(I2C1_SDA, I2C1_SCL);
  Wire.begin(I2C0_SDA, I2C0_SCL);
  XPowersLibInterface* axp = new XPowersAXP2101(Wire1);
  if (!axp->init()) { delete axp; return false; }
  s_pmu = axp;

  // Sequence mirrors LilyGO LoRaBoards.cpp for T_BEAM_S3_SUPREME.
  axp->setPowerChannelVoltage(XPOWERS_ALDO4, 3300); axp->enablePowerOutput(XPOWERS_ALDO4); // GNSS
  axp->setPowerChannelVoltage(XPOWERS_ALDO3, 3300); axp->enablePowerOutput(XPOWERS_ALDO3); // LoRa
  if (esp_sleep_get_wakeup_cause() == ESP_SLEEP_WAKEUP_UNDEFINED) {
    // Cold boot: power-cycle sensor/SD rails to release any stuck bus
    axp->disablePowerOutput(XPOWERS_ALDO1);
    axp->disablePowerOutput(XPOWERS_ALDO2);
    axp->disablePowerOutput(XPOWERS_BLDO1);
    delay(250);
  }
  axp->setPowerChannelVoltage(XPOWERS_ALDO1, 3300); axp->enablePowerOutput(XPOWERS_ALDO1); // sensors
  axp->setPowerChannelVoltage(XPOWERS_ALDO2, 3300); axp->enablePowerOutput(XPOWERS_ALDO2); // sensors
  axp->setPowerChannelVoltage(XPOWERS_BLDO1, 3300); axp->enablePowerOutput(XPOWERS_BLDO1); // SD
  axp->setPowerChannelVoltage(XPOWERS_BLDO2, 3300); axp->enablePowerOutput(XPOWERS_BLDO2);
  axp->disablePowerOutput(XPOWERS_DCDC2);
  axp->disablePowerOutput(XPOWERS_DLDO1);
  axp->disablePowerOutput(XPOWERS_DLDO2);
  axp->disablePowerOutput(XPOWERS_VBACKUP);
  axp->enableBattVoltageMeasure();
  axp->enableVbusVoltageMeasure();
  axp->enableSystemVoltageMeasure();
  // GNSS enable pin (active high on Supreme)
  pinMode(GPS_EN, OUTPUT);
  digitalWrite(GPS_EN, HIGH);
  delay(50);
  return true;

#elif defined(BOARD_TBEAM_V11)
  Wire.begin(I2C0_SDA, I2C0_SCL);
  XPowersLibInterface* axp = new XPowersAXP192(Wire);
  if (!axp->init()) { delete axp; return false; }
  s_pmu = axp;
  axp->setPowerChannelVoltage(XPOWERS_LDO2, 3300); axp->enablePowerOutput(XPOWERS_LDO2);   // LoRa
  axp->setPowerChannelVoltage(XPOWERS_LDO3, 3300); axp->enablePowerOutput(XPOWERS_LDO3);   // GNSS
  axp->setPowerChannelVoltage(XPOWERS_DCDC1, 3300); axp->enablePowerOutput(XPOWERS_DCDC1); // OLED/header 3V3
  axp->enablePowerOutput(XPOWERS_DCDC3);                                                    // ESP32 core (keep on)
  axp->disablePowerOutput(XPOWERS_DCDC2);
  axp->enableBattVoltageMeasure();
  axp->enableVbusVoltageMeasure();
  delay(50);
  return true;
#endif
}

PmuStatus pmuStatus() {
  PmuStatus st;
  if (!s_pmu) return st;
  st.found = true;
#if defined(BOARD_TBEAM_SUPREME)
  st.model = "AXP2101";
#else
  st.model = "AXP192";
#endif
  st.battMv = s_pmu->getBattVoltage();
  st.vbusMv = s_pmu->getVbusVoltage();
  st.charging = s_pmu->isCharging();
  st.batteryPresent = s_pmu->isBatteryConnect();
  return st;
}

void printPowerRails(Print& out) {
  if (!s_pmu) { out.println("PMU: not found"); return; }
  auto st = pmuStatus();
  out.printf("PMU: %s  batt=%umV present=%d charging=%d vbus=%umV\n",
             st.model, st.battMv, st.batteryPresent, st.charging, st.vbusMv);
#if defined(BOARD_TBEAM_SUPREME)
  const struct { uint8_t ch; const char* n; } rails[] = {
    {XPOWERS_ALDO1, "ALDO1 sensors"}, {XPOWERS_ALDO2, "ALDO2 sensors"},
    {XPOWERS_ALDO3, "ALDO3 LoRa"},    {XPOWERS_ALDO4, "ALDO4 GNSS"},
    {XPOWERS_BLDO1, "BLDO1 SD"},      {XPOWERS_BLDO2, "BLDO2"}};
#else
  const struct { uint8_t ch; const char* n; } rails[] = {
    {XPOWERS_DCDC1, "DCDC1 3V3 hdr/OLED"}, {XPOWERS_DCDC3, "DCDC3 ESP32"},
    {XPOWERS_LDO2, "LDO2 LoRa"},           {XPOWERS_LDO3, "LDO3 GNSS"}};
#endif
  for (auto& r : rails)
    out.printf("  %-20s %s %umV\n", r.n, s_pmu->isPowerChannelEnable(r.ch) ? "ON " : "off",
               s_pmu->getPowerChannelVoltage(r.ch));
}

// ---------------- power key ----------------
#if defined(BOARD_TBEAM_SUPREME)
static XPowersAXP2101* axp2101() { return static_cast<XPowersAXP2101*>(s_pmu); }
#endif

void printPowerKey(Print& out) {
#if defined(BOARD_TBEAM_SUPREME)
  if (!s_pmu) { out.println("power key: PMU not found"); return; }
  auto* a = axp2101();
  int en = a->readRegister(XPOWERS_AXP2101_PWROFF_EN), lv = a->readRegister(XPOWERS_AXP2101_IRQ_OFF_ON_LEVEL_CTRL);
  int ie = a->readRegister(XPOWERS_AXP2101_INTEN2);
  static const char* off[] = {"4 s", "6 s", "8 s", "10 s"};
  static const char* irq[] = {"1 s", "1.5 s", "2 s", "2.5 s"};
  out.printf("power key: PWROFF_EN=0x%02X (long-press %s, %s)  level=0x%02X (off after %s, long-IRQ at %s)  INTEN2=0x%02X\n",
             en, (en & 0x02) ? "ENABLED" : "disabled", (en & 0x01) ? "restarts" : "powers off", lv,
             off[(lv >> 2) & 3], irq[(lv >> 4) & 3], ie);
#elif defined(BOARD_TBEAM_V11)
  out.println("power key: AXP192 (hardware long-press off, default ~6 s)");
#endif
}

void configurePowerKey(Print& out) {
  if (!s_pmu) return;
#if defined(BOARD_TBEAM_SUPREME)
  auto* a = axp2101();
  // Hardware fallback: hold PWR 6 s -> the PMU cuts power by itself (works even if the firmware is hung).
  a->enableLongPressShutdown();
  a->setLongPressPowerOFF();
  a->setPowerKeyPressOffTime(XPOWERS_POWEROFF_6S);
  // Firmware path: a 2 s hold raises the long-press IRQ -> we flush the log and power off cleanly.
  a->setIrqLevelTime(XPOWERS_AXP2101_IRQ_TIME_2S);
  a->disableIRQ(XPOWERS_AXP2101_ALL_IRQ);
  a->clearIrqStatus();
  a->enableIRQ(XPOWERS_AXP2101_PKEY_SHORT_IRQ | XPOWERS_AXP2101_PKEY_LONG_IRQ);
  pinMode(PMU_IRQ, INPUT_PULLUP);
#endif
  printPowerKey(out);
}

int pollPowerKey() {
#if defined(BOARD_TBEAM_SUPREME)
  if (!s_pmu || digitalRead(PMU_IRQ) != LOW) return 0;   // IRQ line is active-low; nothing pending
  auto* a = axp2101();
  a->getIrqStatus();
  int r = a->isPekeyLongPressIrq() ? 2 : a->isPekeyShortPressIrq() ? 1 : 0;
  a->clearIrqStatus();
  return r;
#else
  return 0;
#endif
}

void powerOff() {
  if (!s_pmu) return;
#if defined(BOARD_TBEAM_SUPREME)
  axp2101()->clearIrqStatus();
  axp2101()->shutdown();
#elif defined(BOARD_TBEAM_V11)
  static_cast<XPowersAXP192*>(s_pmu)->shutdown();
#endif
}

#endif  // board

void i2cScan(TwoWire& bus, const char* name, Print& out) {
  char b[24];
  out.print("I2C scan "); out.print(name); out.print(":");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    bus.beginTransmission(a);
    if (bus.endTransmission() == 0) { snprintf(b, sizeof b, " 0x%02X", a); out.print(b); n++; }
  }
  snprintf(b, sizeof b, "  (%d device%s)", n, n == 1 ? "" : "s"); out.println(b);
}

}  // namespace board
