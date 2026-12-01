#pragma once
#include <Arduino.h>
#include <Wire.h>
#include "board_pins.h"

namespace board {

struct PmuStatus {
  bool     found = false;
  const char* model = "none";
  uint16_t battMv = 0;
  uint16_t vbusMv = 0;
  bool     charging = false;
  bool     batteryPresent = false;
};

// Bring up the PMU and enable the radio, GNSS, and sensor rails.
// Returns false if the PMU is not found (rails may already be on from a previous firmware).
bool beginPower();
PmuStatus pmuStatus();
float batteryVolts();          // 0 if unknown
// Power button (T-Beams: AXP PWR key). pollPowerKey() returns 1 = short press, 2 = long press, 0 = none.
// powerOff() cuts every PMU rail (wake again with the PWR button); does nothing on boards without a PMU.
void configurePowerKey(Print& out);
int  pollPowerKey();
void powerOff();
void printPowerKey(Print& out);
void printPowerRails(Print& out);

// I2C bus helpers
TwoWire& sensorBus();   // Supreme: Wire (17/18); v1.1: Wire (21/22); RAK4631: Wire (13/14)
void i2cScan(TwoWire& bus, const char* name, Print& out);

}  // namespace board
