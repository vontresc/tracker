// Tracker sensor task (Phase 5): QMI8658 IMU (SPI) + QMC6310 mag + BME280 baro (I2C) -> Madgwick attitude,
// gyro auto-zero, and the flight state machine, all in a dedicated FreeRTOS task at 250 Hz so the main
// loop (GNSS parsing, LoRa TDMA, web, OLED) never starves the sensors and vice versa.
// The sensor I2C bus is shared with the OLED: take i2cLock() around any other Wire use.
#pragma once
#include <Arduino.h>
#include "proto.h"

namespace sensors {

struct Snapshot {
  bool imuOk = false, magOk = false, magCal = false, baroOk = false;
  float ax = 0, ay = 0, az = 0;          // m/s^2 body
  float gx = 0, gy = 0, gz = 0;          // deg/s, bias-corrected
  float mx = 0, my = 0, mz = 0;          // gauss (calibrated if cal loaded)
  float accelG = 1.0f;                   // |a| / g0
  float roll = 0, pitch = 0, heading = 0;   // ROCKET frame: roll = spin about the long axis, pitch = nose elevation,
                                           // heading = compass direction the nose leans toward (meaningless when vertical)
  float tilt = 0;                          // nose angle off vertical
  uint8_t noseAxis = 2, faceAxis = 4;      // flight::Axis values (default +Y nose = top of the T-Beam, +Z face)
  bool  gyroZeroed = false;
  float gyroBias[3] = {0, 0, 0};
  float pressurePa = 0, tempC = 0;
  proto::FlightState state = proto::FlightState::Pad;
  float relAlt = 0, vz = 0, maxAlt = 0, padPa = 0;
  uint32_t falseLaunches = 0;
  uint32_t imuSamples = 0, baroSamples = 0;
  float imuHz = 0, baroHz = 0;
};

bool begin(float magDeclinationDeg);    // init hardware + start the task (call after board::beginPower)
Snapshot get();                          // thread-safe copy
void setGps(bool valid, float altMslM, float vzUpMps);   // fed from the main loop's NAV-PVT
void rearm();                            // flight SM back to PAD + re-zero gyro
void calStart();
bool calFinish();
bool calActive();
void setDeclination(float deg);
// Body axis that points out of the rocket's nose (default +Y = the T-Beam's top edge / antenna end).
void setNoseAxis(uint8_t axis);

// Mutex for the shared sensor I2C bus (Wire, SDA17/SCL18). OLED drawing must hold it.
bool i2cLock(uint32_t timeoutMs = 50);
void i2cUnlock();

}  // namespace sensors
