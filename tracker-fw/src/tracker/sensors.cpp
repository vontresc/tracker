#include "sensors.h"
#include <Adafruit_BME280.h>
#include <ImuDrv.hpp>
#include <MagnetometerDrv.hpp>
#include <Preferences.h>
#include <SPI.h>
#include "attitude.h"
#include "board.h"
#include "flight_sm.h"

namespace sensors {

static SensorQMI8658 s_imu;
static SensorQMC6310 s_mag;
static Adafruit_BME280 s_bme;
static SPIClass s_spi(HSPI);
static flight::Madgwick s_ahrs(0.08f);
static flight::MagCal s_cal;
static flight::FlightSm s_sm;

static SemaphoreHandle_t s_i2c = nullptr;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static Snapshot s_work, s_pub;            // task-owned working copy, published copy
static volatile bool s_calActive = false, s_rearmReq = false;
static float s_decl = 0;
static uint8_t s_nose = (uint8_t)flight::Axis::PY;
static bool s_gpsValid = false; static float s_gpsAlt = 0, s_gpsVz = 0;

// gyro auto-zero (boot + rearm): need ~2 s of stillness
static struct { bool active = true; uint32_t n = 0, startMs = 0; double s[3] = {0, 0, 0}, ss[3] = {0, 0, 0}; } s_zero;

bool i2cLock(uint32_t t) { return s_i2c && xSemaphoreTake(s_i2c, pdMS_TO_TICKS(t)) == pdTRUE; }
void i2cUnlock() { if (s_i2c) xSemaphoreGive(s_i2c); }

static void loadCal() {
  Preferences p; p.begin("magcal", true);
  if (p.getBytesLength("c") == 6 * sizeof(float)) {
    float b[6]; p.getBytes("c", b, sizeof b);
    for (int i = 0; i < 3; i++) { s_cal.offset[i] = b[i]; s_cal.scale[i] = b[3 + i]; }
    s_work.magCal = true;
  }
  p.end();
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
  if (++s_zero.n < 500) return;                                // ~2 s at 250 Hz
  bool quiet = true; float mean[3];
  for (int i = 0; i < 3; i++) {
    mean[i] = s_zero.s[i] / s_zero.n;
    double var = s_zero.ss[i] / s_zero.n - (double)mean[i] * mean[i];
    if (var > 0.5 * 0.5) quiet = false;                        // > 0.5 dps std-dev = being handled
  }
  if (!quiet) { s_zero.n = 0; for (int i = 0; i < 3; i++) s_zero.s[i] = s_zero.ss[i] = 0; return; }
  for (int i = 0; i < 3; i++) s_work.gyroBias[i] = mean[i];
  s_work.gyroZeroed = true; s_zero.active = false;
  s_ahrs.initFrom(s_work.ax, s_work.ay, s_work.az, s_work.mx, s_work.my, s_work.mz);
  Serial.printf("[imu] gyro zeroed: bias %.2f %.2f %.2f dps\n", mean[0], mean[1], mean[2]);
}

static void pollImu(float dt) {
  if (!s_work.imuOk || !s_imu.isDataReady(static_cast<uint8_t>(ImuBase::DataReadyMask::ACCEL))) return;
  AccelerometerData a; GyroscopeData g;
  if (!s_imu.readAccel(a) || !s_imu.readGyro(g)) return;
  s_work.ax = a.mps2.x; s_work.ay = a.mps2.y; s_work.az = a.mps2.z;
  s_work.accelG = sqrtf(a.mps2.x * a.mps2.x + a.mps2.y * a.mps2.y + a.mps2.z * a.mps2.z) / 9.80665f;
  zeroFeed(g.dps.x, g.dps.y, g.dps.z, s_work.accelG);
  s_work.gx = g.dps.x - s_work.gyroBias[0]; s_work.gy = g.dps.y - s_work.gyroBias[1]; s_work.gz = g.dps.z - s_work.gyroBias[2];
  const float d2r = 0.0174532925f;
  if (s_work.magOk && s_work.magCal)
    s_ahrs.update(s_work.gx * d2r, s_work.gy * d2r, s_work.gz * d2r, s_work.ax, s_work.ay, s_work.az, s_work.mx, s_work.my, s_work.mz, dt);
  else
    s_ahrs.updateImu(s_work.gx * d2r, s_work.gy * d2r, s_work.gz * d2r, s_work.ax, s_work.ay, s_work.az, dt);
  auto nose = (flight::Axis)s_nose;
  auto ra = flight::rocketAttitude(s_ahrs, nose, flight::defaultFace(nose));
  s_work.pitch = ra.elevationDeg;
  s_work.tilt = ra.tiltDeg;
  s_work.heading = fmodf(ra.leanAzDeg + s_decl + 360.0f, 360.0f);
  s_work.roll = ra.spinDeg;
  s_work.noseAxis = s_nose; s_work.faceAxis = (uint8_t)flight::defaultFace(nose);
  s_work.imuSamples++;
}

static void pollMag() {
  if (!s_work.magOk || !i2cLock(5)) return;
  MagnetometerData m; bool ok = s_mag.readData(m);
  i2cUnlock();
  if (!ok || m.overflow || m.skip_data) return;
  float x = m.magnetic_field.x, y = m.magnetic_field.y, z = m.magnetic_field.z;
  if (s_calActive) s_cal.add(x, y, z);
  if (s_work.magCal) s_cal.apply(x, y, z);
  s_work.mx = x; s_work.my = y; s_work.mz = z;
}

static void pollBaro() {
  if (!s_work.baroOk || !i2cLock(10)) return;
  float p = s_bme.readPressure(), t = s_bme.readTemperature();
  i2cUnlock();
  s_work.pressurePa = p; s_work.tempC = t; s_work.baroSamples++;
  flight::SmInput in;
  in.nowMs = millis();
  in.baroValid = p > 1000 && isfinite(p); in.pressurePa = p;
  in.imuValid = s_work.imuOk; in.accelG = s_work.accelG;
  portENTER_CRITICAL(&s_mux);
  in.gpsValid = s_gpsValid; in.gpsAltM = s_gpsAlt; in.gpsVzMps = s_gpsVz;
  portEXIT_CRITICAL(&s_mux);
  proto::FlightState prev = s_sm.state();
  s_work.state = s_sm.update(in);
  s_work.relAlt = s_sm.relAltM(); s_work.vz = s_sm.vzMps(); s_work.maxAlt = s_sm.maxAltM(); s_work.padPa = s_sm.padPressurePa(); s_work.falseLaunches = s_sm.falseLaunches();
  if (s_work.state != prev)
    Serial.printf("[flight] %s -> %s  rel %.1f m  vz %.1f m/s  max %.1f m\n", flight::stateName(prev), s_sm.name(),
                  s_work.relAlt, s_work.vz, s_work.maxAlt);
}

static void task(void*) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t lastUs = micros(), lastMag = 0, lastBaro = 0, rateT0 = millis(), imu0 = 0, baro0 = 0;
  s_ahrs.initFrom(0, 0, 1, 0, 0, 0);
  for (;;) {
    if (s_rearmReq) { s_rearmReq = false; s_sm.reset(); zeroStart(); }
    uint32_t nowUs = micros();
    float dt = (nowUs - lastUs) * 1e-6f; lastUs = nowUs;
    if (dt > 0.1f) dt = 0.1f;
    pollImu(dt);
    uint32_t now = millis();
    if (now - lastMag >= 10) { lastMag = now; pollMag(); }
    if (now - lastBaro >= 40) { lastBaro = now; pollBaro(); }
    if (now - rateT0 >= 2000) {
      s_work.imuHz = (s_work.imuSamples - imu0) * 1000.0f / (now - rateT0);
      s_work.baroHz = (s_work.baroSamples - baro0) * 1000.0f / (now - rateT0);
      imu0 = s_work.imuSamples; baro0 = s_work.baroSamples; rateT0 = now;
    }
    portENTER_CRITICAL(&s_mux); s_pub = s_work; portEXIT_CRITICAL(&s_mux);
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(4));          // 250 Hz
  }
}

bool begin(float declDeg) {
  s_decl = declDeg;
  s_i2c = xSemaphoreCreateMutex();
  board::sensorBus().setClock(400000);
  // IMU on SPI (bus shared with the SD card: keep SD deselected)
  pinMode(SD_CS, OUTPUT); digitalWrite(SD_CS, HIGH);
  s_spi.begin(SPI1_SCK, SPI1_MISO, SPI1_MOSI, IMU_CS);
  s_work.imuOk = s_imu.begin(s_spi, IMU_CS, SPI1_MOSI, SPI1_MISO, SPI1_SCK);
  if (s_work.imuOk) {
    s_imu.configAccel(AccelFullScaleRange::FS_16G, 250.0f, SensorQMI8658::LpfMode::MODE_0);
    s_imu.configGyro(GyroFullScaleRange::FS_2000_DPS, 224.2f, SensorQMI8658::LpfMode::MODE_0);
    s_imu.enableAccel(); s_imu.enableGyro();
  }
  s_work.magOk = s_mag.begin(board::sensorBus(), QMC6310U_SLAVE_ADDRESS, I2C0_SDA, I2C0_SCL) &&
                 s_mag.configMagnetometer(OperationMode::CONTINUOUS_MEASUREMENT, MagFullScaleRange::FS_8G, 100.0f,
                                          MagOverSampleRatio::OSR_8, MagDownSampleRatio::DSR_1);
  s_work.baroOk = s_bme.begin(0x77, &board::sensorBus()) || s_bme.begin(0x76, &board::sensorBus());
  if (s_work.baroOk)
    s_bme.setSampling(Adafruit_BME280::MODE_NORMAL, Adafruit_BME280::SAMPLING_X2, Adafruit_BME280::SAMPLING_X16,
                      Adafruit_BME280::SAMPLING_X1, Adafruit_BME280::FILTER_X4, Adafruit_BME280::STANDBY_MS_0_5);
  loadCal();
  s_sm.reset();
  zeroStart();
  s_pub = s_work;
  Serial.printf("IMU QMI8658: %s  MAG QMC6310: %s  BARO BME280: %s  magcal: %s  decl %.1f deg\n", s_work.imuOk ? "OK" : "FAIL",
                s_work.magOk ? "OK" : "FAIL", s_work.baroOk ? "OK" : "FAIL", s_work.magCal ? "loaded" : "none", s_decl);
  // Core 1 (Arduino loop core), priority above loop() so sampling is never preempted by TX/web/OLED.
  xTaskCreatePinnedToCore(task, "sensors", 6144, nullptr, 3, nullptr, 1);
  return s_work.imuOk || s_work.baroOk;
}

Snapshot get() { Snapshot c; portENTER_CRITICAL(&s_mux); c = s_pub; portEXIT_CRITICAL(&s_mux); return c; }

void setGps(bool valid, float alt, float vz) {
  portENTER_CRITICAL(&s_mux); s_gpsValid = valid; s_gpsAlt = alt; s_gpsVz = vz; portEXIT_CRITICAL(&s_mux);
}

void rearm() { s_rearmReq = true; }
void calStart() { s_cal.reset(); s_calActive = true; s_work.magCal = false; Serial.println("[magcal] rotate slowly through every orientation, then finish"); }
bool calActive() { return s_calActive; }
bool calFinish() {
  s_calActive = false;
  if (!s_cal.solve(0.05f)) { Serial.println("[magcal] not enough rotation — try again"); loadCal(); return false; }
  float b[6] = {s_cal.offset[0], s_cal.offset[1], s_cal.offset[2], s_cal.scale[0], s_cal.scale[1], s_cal.scale[2]};
  Preferences p; p.begin("magcal", false); p.putBytes("c", b, sizeof b); p.end();
  s_work.magCal = true;
  Serial.printf("[magcal] saved offset (%.3f %.3f %.3f) G scale (%.2f %.2f %.2f)\n", b[0], b[1], b[2], b[3], b[4], b[5]);
  return true;
}
void setDeclination(float d) { s_decl = d; }
void setNoseAxis(uint8_t a) { if (a < 6) s_nose = a; }

}  // namespace sensors
