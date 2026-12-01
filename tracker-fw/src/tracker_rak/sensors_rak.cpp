// WisBlock tracker sensor task: RAK12033 IIM-42652 IMU (slot D) + RAK1902 LPS22HB baro (slot C), both I2C.
// Same interface as the T-Beam tracker (src/tracker/sensors.h): Madgwick 6-DoF attitude, gyro auto-zero,
// flight state machine, all in a FreeRTOS task at 250 Hz. There is no magnetometer on this build, so the
// attitude is IMU-only: pitch/tilt are good, heading/spin drift slowly (mag cal calls report "unsupported").
#include "../tracker/sensors.h"
#include <Wire.h>
#include <initializer_list>
#include "attitude.h"
#include "board.h"
#include "flight_sm.h"

namespace sensors {

static flight::Madgwick s_ahrs(0.08f);
static flight::FlightSm s_sm;
static SemaphoreHandle_t s_i2c = nullptr;
static Snapshot s_work, s_pub;
static volatile bool s_rearmReq = false;
static float s_decl = 0;
static uint8_t s_nose = (uint8_t)flight::Axis::PY;
static bool s_gpsValid = false; static float s_gpsAlt = 0, s_gpsVz = 0;
static uint8_t s_imuAddr = 0x69, s_baroAddr = 0x5C;

static struct { bool active = true; uint32_t n = 0, startMs = 0; double s[3] = {0, 0, 0}, ss[3] = {0, 0, 0}; } s_zero;

bool i2cLock(uint32_t t) { return s_i2c && xSemaphoreTake(s_i2c, pdMS_TO_TICKS(t)) == pdTRUE; }
void i2cUnlock() { if (s_i2c) xSemaphoreGive(s_i2c); }

// ---------- I2C register access ----------
static bool rd(uint8_t a, uint8_t reg, uint8_t* b, size_t n) {
  Wire.beginTransmission(a); Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(a, (uint8_t)n) != n) return false;
  for (size_t i = 0; i < n; i++) b[i] = Wire.read();
  return true;
}
static bool wr(uint8_t a, uint8_t reg, uint8_t v) { Wire.beginTransmission(a); Wire.write(reg); Wire.write(v); return Wire.endTransmission() == 0; }

// ---------- IIM-42652: ±16 g (2048 LSB/g), ±2000 dps (16.4 LSB/dps), 1 kHz ODR, low-noise ----------
static bool imuInit() {
  for (uint8_t a : {(uint8_t)0x69, (uint8_t)0x68}) {
    uint8_t who = 0;
    if (rd(a, 0x75, &who, 1) && who == 0x6F) {
      s_imuAddr = a;
      wr(a, 0x76, 0x00); wr(a, 0x4F, 0x06); wr(a, 0x50, 0x06); wr(a, 0x4E, 0x0F);
      delay(50);
      return true;
    }
  }
  return false;
}
// ---------- LPS22HB: 75 Hz ODR, BDU, LPF ODR/9 ----------
static bool baroInit() {
  for (uint8_t a : {(uint8_t)0x5C, (uint8_t)0x5D}) {
    uint8_t who = 0;
    if (rd(a, 0x0F, &who, 1) && who == 0xB1) { s_baroAddr = a; wr(a, 0x10, 0x50 | 0x08 | 0x02); return true; }
  }
  return false;
}

static void zeroStart() { s_zero = {}; s_zero.active = true; s_zero.startMs = millis(); }
static void zeroFeed(float gx, float gy, float gz, float accelG) {
  if (!s_zero.active) return;
  bool still = fabsf(accelG - 1.0f) < 0.05f;
  if (!still || millis() - s_zero.startMs > 30000) {
    if (millis() - s_zero.startMs > 30000) { s_zero.active = false; Serial.println("[imu] gyro zero gave up (board never still)"); }
    s_zero.n = 0; for (int i = 0; i < 3; i++) s_zero.s[i] = s_zero.ss[i] = 0;
    return;
  }
  const float g[3] = {gx, gy, gz};
  for (int i = 0; i < 3; i++) { s_zero.s[i] += g[i]; s_zero.ss[i] += (double)g[i] * g[i]; }
  if (++s_zero.n < 500) return;                                   // ~2 s at 250 Hz
  bool quiet = true; float mean[3];
  for (int i = 0; i < 3; i++) {
    mean[i] = s_zero.s[i] / s_zero.n;
    double var = s_zero.ss[i] / s_zero.n - (double)mean[i] * mean[i];
    if (var > 0.25) quiet = false;
  }
  if (!quiet) { s_zero.n = 0; for (int i = 0; i < 3; i++) s_zero.s[i] = s_zero.ss[i] = 0; return; }
  for (int i = 0; i < 3; i++) s_work.gyroBias[i] = mean[i];
  s_work.gyroZeroed = true; s_zero.active = false;
  s_ahrs.initFrom(s_work.ax, s_work.ay, s_work.az, 0, 0, 0);
  Serial.printf("[imu] gyro zeroed: bias %.2f %.2f %.2f dps\n", mean[0], mean[1], mean[2]);
}

static void pollImu(float dt) {
  if (!s_work.imuOk || !i2cLock(5)) return;
  uint8_t b[12]; bool ok = rd(s_imuAddr, 0x1F, b, 12);          // ACCEL_DATA_X1 .. GYRO_DATA_Z0
  i2cUnlock();
  if (!ok) return;
  auto s16 = [&](int i) { return (int16_t)(b[i] << 8 | b[i + 1]); };
  const float g0 = 9.80665f;
  s_work.ax = s16(0) / 2048.0f * g0; s_work.ay = s16(2) / 2048.0f * g0; s_work.az = s16(4) / 2048.0f * g0;
  float gx = s16(6) / 16.4f, gy = s16(8) / 16.4f, gz = s16(10) / 16.4f;
  s_work.accelG = sqrtf(s_work.ax * s_work.ax + s_work.ay * s_work.ay + s_work.az * s_work.az) / g0;
  zeroFeed(gx, gy, gz, s_work.accelG);
  s_work.gx = gx - s_work.gyroBias[0]; s_work.gy = gy - s_work.gyroBias[1]; s_work.gz = gz - s_work.gyroBias[2];
  const float d2r = 0.0174532925f;
  s_ahrs.updateImu(s_work.gx * d2r, s_work.gy * d2r, s_work.gz * d2r, s_work.ax, s_work.ay, s_work.az, dt);
  auto nose = (flight::Axis)s_nose;
  auto ra = flight::rocketAttitude(s_ahrs, nose, flight::defaultFace(nose));
  s_work.pitch = ra.elevationDeg; s_work.tilt = ra.tiltDeg;
  s_work.heading = fmodf(ra.leanAzDeg + s_decl + 360.0f, 360.0f);   // IMU-only: relative to boot yaw
  s_work.roll = ra.spinDeg;
  s_work.noseAxis = s_nose; s_work.faceAxis = (uint8_t)flight::defaultFace(nose);
  s_work.imuSamples++;
}

static void pollBaro() {
  if (!s_work.baroOk || !i2cLock(10)) return;
  uint8_t b[5]; bool ok = rd(s_baroAddr, 0x28, b, 5);
  i2cUnlock();
  if (!ok) return;
  int32_t raw = (int32_t)((uint32_t)b[2] << 16 | (uint32_t)b[1] << 8 | b[0]);
  if (raw & 0x800000) raw |= 0xFF000000;
  float p = raw / 4096.0f * 100.0f;                                 // hPa -> Pa
  s_work.pressurePa = p; s_work.tempC = (int16_t)(b[4] << 8 | b[3]) / 100.0f; s_work.baroSamples++;
  flight::SmInput in;
  in.nowMs = millis();
  in.baroValid = p > 1000 && isfinite(p); in.pressurePa = p;
  in.imuValid = s_work.imuOk; in.accelG = s_work.accelG;
  taskENTER_CRITICAL();
  in.gpsValid = s_gpsValid; in.gpsAltM = s_gpsAlt; in.gpsVzMps = s_gpsVz;
  taskEXIT_CRITICAL();
  proto::FlightState prev = s_sm.state();
  s_work.state = s_sm.update(in);
  s_work.relAlt = s_sm.relAltM(); s_work.vz = s_sm.vzMps(); s_work.maxAlt = s_sm.maxAltM();
  s_work.padPa = s_sm.padPressurePa(); s_work.falseLaunches = s_sm.falseLaunches();
  if (s_work.state != prev)
    Serial.printf("[flight] %s -> %s  rel %.1f m  vz %.1f m/s  max %.1f m\n", flight::stateName(prev), s_sm.name(),
                  s_work.relAlt, s_work.vz, s_work.maxAlt);
}

static void task(void*) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t lastUs = micros(), lastBaro = 0, rateT0 = millis(), imu0 = 0, baro0 = 0;
  s_ahrs.initFrom(0, 0, 1, 0, 0, 0);
  for (;;) {
    if (s_rearmReq) { s_rearmReq = false; s_sm.reset(); zeroStart(); }
    uint32_t nowUs = micros();
    float dt = (nowUs - lastUs) * 1e-6f; lastUs = nowUs;
    if (dt > 0.1f) dt = 0.1f;
    pollImu(dt);
    uint32_t now = millis();
    if (now - lastBaro >= 40) { lastBaro = now; pollBaro(); }
    if (now - rateT0 >= 2000) {
      s_work.imuHz = (s_work.imuSamples - imu0) * 1000.0f / (now - rateT0);
      s_work.baroHz = (s_work.baroSamples - baro0) * 1000.0f / (now - rateT0);
      imu0 = s_work.imuSamples; baro0 = s_work.baroSamples; rateT0 = now;
    }
    taskENTER_CRITICAL(); s_pub = s_work; taskEXIT_CRITICAL();
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(4));                       // 250 Hz
  }
}

bool begin(float declDeg) {
  s_decl = declDeg;
  s_i2c = xSemaphoreCreateMutex();
  s_work.imuOk = imuInit();
  s_work.baroOk = baroInit();
  s_work.magOk = false; s_work.magCal = false;
  s_sm.reset();
  zeroStart();
  s_pub = s_work;
  Serial.printf("IMU IIM-42652: %s (0x%02X)  BARO LPS22HB: %s (0x%02X)  MAG: none (IMU-only attitude)\n",
                s_work.imuOk ? "OK" : "FAIL", s_imuAddr, s_work.baroOk ? "OK" : "FAIL", s_baroAddr);
  // Above the Arduino loop task so sampling is never held off by radio TX or serial work.
  xTaskCreate(task, "sensors", 1024, nullptr, TASK_PRIO_NORMAL, nullptr);
  return s_work.imuOk || s_work.baroOk;
}

Snapshot get() { Snapshot c; taskENTER_CRITICAL(); c = s_pub; taskEXIT_CRITICAL(); return c; }
void setGps(bool v, float alt, float vz) { taskENTER_CRITICAL(); s_gpsValid = v; s_gpsAlt = alt; s_gpsVz = vz; taskEXIT_CRITICAL(); }
void rearm() { s_rearmReq = true; }
void calStart() { Serial.println("[magcal] no magnetometer on this tracker"); }
bool calFinish() { return false; }
bool calActive() { return false; }
void setDeclination(float d) { s_decl = d; }
void setNoseAxis(uint8_t a) { if (a < 6) s_nose = a; }

}  // namespace sensors
