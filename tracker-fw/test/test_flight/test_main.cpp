#include <unity.h>
#include <math.h>
#include <stdlib.h>
#include "attitude.h"
#include "flight_sm.h"
#include "geo.h"

using namespace flight;
using proto::FlightState;

void setUp() {}
void tearDown() {}

static constexpr float kPad = 98900.0f;   // Pa, ~ 200 m MSL
static float pressureAt(float altRel) {   // inverse of geo::baroAltitudeM(p, kPad)
  return kPad * powf(1.0f - altRel / 44330.0f, 5.255f);
}
static float noise(float amp) { return amp * ((rand() / (float)RAND_MAX) * 2.0f - 1.0f); }

struct Sim {
  // simple 1-D rocket: thrust 1.8 s @ net 8 g, drag-free coast, drogue at apogee -> 25 m/s, main at 150 m -> 6 m/s
  float alt = 0, vz = 0, t = 0; bool chute = false, mainOut = false;
  float accelG = 1.0f;  // |a| measured by IMU (includes gravity reaction on the pad)
  void step(float dt) {
    float a;   // m/s^2 net, up
    if (t < 1.8f) { a = 8.0f * 9.81f; accelG = 9.0f; }
    else if (!chute) { a = -9.81f; accelG = 0.05f; if (vz <= 0) chute = true; }
    else { float target = mainOut ? -6.0f : -25.0f; a = (target - vz) * 2.0f; accelG = 1.0f + fabsf(a) / 9.81f;
           if (!mainOut && alt < 150) mainOut = true; }
    vz += a * dt; alt += vz * dt; t += dt;
    if (alt <= 0 && t > 2) { alt = 0; vz = 0; accelG = 1.0f; }
  }
};

static FlightState runFlight(bool useImu, float baroNoisePa, float& apogeeSeen, float& maxAltOut,
                             uint32_t& tBoost, uint32_t& tCoast, uint32_t& tDesc, uint32_t& tLand, float& trueApogee) {
  FlightSm sm; Sim s; srand(42);
  uint32_t ms = 0; tBoost = tCoast = tDesc = tLand = 0; apogeeSeen = 0; trueApogee = 0;
  FlightState prev = FlightState::Pad;
  // 20 s on the pad first (pad reference accumulation, noise must not trigger launch)
  for (; ms < 20000; ms += 100) {
    SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(0) + noise(baroNoisePa);
    in.imuValid = useImu; in.accelG = 1.0f + noise(0.05f);
    TEST_ASSERT_EQUAL((int)FlightState::Pad, (int)sm.update(in));
  }
  const float dt = 0.02f;   // 50 Hz flight sim, SM fed every sample
  for (int i = 0; i < 300 / dt; i++) {
    s.step(dt); ms += 20;
    if (s.alt > trueApogee) trueApogee = s.alt;
    SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(s.alt) + noise(baroNoisePa);
    in.imuValid = useImu; in.accelG = s.accelG + noise(0.05f);
    FlightState st = sm.update(in);
    if (st != prev) {
      if (st == FlightState::Boost) tBoost = ms;
      if (st == FlightState::Coast) tCoast = ms;
      if (st == FlightState::Descent) { tDesc = ms; apogeeSeen = sm.relAltM(); }
      if (st == FlightState::Landed) tLand = ms;
      prev = st;
    }
    if (st == FlightState::Landed) break;
  }
  maxAltOut = sm.maxAltM();
  return sm.state();
}

void test_full_flight_with_imu() {
  float apo, maxAlt, trueApo; uint32_t b, c, d, l;
  FlightState end = runFlight(true, 3.0f, apo, maxAlt, b, c, d, l, trueApo);
  TEST_ASSERT_EQUAL((int)FlightState::Landed, (int)end);
  TEST_ASSERT_TRUE(b > 20000 && b < 20400);              // launch detected within 0.4 s of ignition
  TEST_ASSERT_TRUE(c > b + 1500 && c < b + 2600);         // burnout near 1.8 s
  TEST_ASSERT_TRUE(d > c);
  TEST_ASSERT_FLOAT_WITHIN(trueApo * 0.03f, trueApo, maxAlt);   // apogee estimate within 3 %
  TEST_ASSERT_TRUE(l > d);
}

void test_full_flight_baro_only() {
  float apo, maxAlt, trueApo; uint32_t b, c, d, l;
  FlightState end = runFlight(false, 3.0f, apo, maxAlt, b, c, d, l, trueApo);
  TEST_ASSERT_EQUAL((int)FlightState::Landed, (int)end);
  TEST_ASSERT_TRUE(b > 20000 && b < 21500);              // baro-only launch detect is slower (climb rate + 500 ms hold)
  TEST_ASSERT_TRUE(d > c && c >= b);
  TEST_ASSERT_FLOAT_WITHIN(trueApo * 0.03f, trueApo, maxAlt);
}

void test_noisy_pad_no_false_launch() {
  FlightSm sm; srand(7);
  for (uint32_t ms = 0; ms < 600000; ms += 100) {        // 10 min on the pad, 15 Pa (~1.3 m) noise
    SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(0) + noise(15.0f);
    in.imuValid = true; in.accelG = 1.0f + noise(0.3f);   // handling bumps up to 1.3 g
    TEST_ASSERT_EQUAL((int)FlightState::Pad, (int)sm.update(in));
  }
}

void test_pressure_step_door_slam_no_launch() {
  FlightSm sm;
  for (uint32_t ms = 0; ms < 10000; ms += 100) { SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(0); sm.update(in); }
  // sudden -40 Pa step (car door / gust) held 2 s => looks like +3.4 m jump, but no sustained climb
  for (uint32_t ms = 10000; ms < 12000; ms += 100) {
    SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(0) - 40; in.imuValid = true; in.accelG = 1.0f;
    TEST_ASSERT_EQUAL((int)FlightState::Pad, (int)sm.update(in));
  }
}

void test_elevator_no_launch() {
  FlightSm sm;
  uint32_t ms = 0;
  for (; ms < 10000; ms += 100) { SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(0); sm.update(in); }
  float alt = 0;   // elevator: 3 m/s up for 20 s (60 m) — fast building elevator, below 15 m/s launch climb
  for (int i = 0; i < 200; i++, ms += 100) {
    alt += 0.3f;
    SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(alt); in.imuValid = true; in.accelG = 1.05f;
    TEST_ASSERT_EQUAL((int)FlightState::Pad, (int)sm.update(in));
  }
}

void test_walk_bump_no_flight() {
  // Walking with the tracker: repeated >2.5 g jolts (footsteps, a bump), +-1 m baro noise, no real climb.
  FlightSm sm; srand(11); uint32_t ms = 0;
  for (; ms < 10000; ms += 40) { SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(0); in.imuValid = true; in.accelG = 1.0f; sm.update(in); }
  FlightState worst = FlightState::Pad;
  for (; ms < 10000 + 300000; ms += 40) {                 // 5-minute walk
    SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(1.0f * sinf(ms / 20000.0f)) + noise(8.0f);
    in.imuValid = true; in.accelG = (ms % 2000 < 160) ? 3.2f : 1.0f + noise(0.2f);   // a hard jolt every 2 s
    FlightState st = sm.update(in);
    if (st == FlightState::Landed || st == FlightState::Descent) worst = st;
  }
  TEST_ASSERT_TRUE(worst != FlightState::Landed);
  TEST_ASSERT_EQUAL((int)FlightState::Pad, (int)sm.state());
  TEST_ASSERT_TRUE(sm.falseLaunches() > 0);
}

void test_gps_only_fallback() {
  FlightSm sm; uint32_t ms = 0;
  for (; ms < 5000; ms += 500) { SmInput in; in.nowMs = ms; in.gpsValid = true; in.gpsAltM = 260; in.gpsVzMps = 0; sm.update(in); }
  // climb 40 m/s for 10 s
  float alt = 260; FlightState st = FlightState::Pad;
  for (int i = 0; i < 20; i++, ms += 500) { alt += 20; SmInput in; in.nowMs = ms; in.gpsValid = true; in.gpsAltM = alt; in.gpsVzMps = 40; st = sm.update(in); }
  TEST_ASSERT_TRUE(st == FlightState::Boost || st == FlightState::Coast);
  for (int i = 0; i < 6; i++, ms += 500) { SmInput in; in.nowMs = ms; in.gpsValid = true; in.gpsAltM = alt; in.gpsVzMps = -2; st = sm.update(in); }
  TEST_ASSERT_EQUAL((int)FlightState::Descent, (int)st);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 400.0f, sm.maxAltM());
}

void test_irregular_dt_stable_on_pad() {
  // Regression: real loop timing jitters 20-150 ms with occasional 1-3 s stalls (OTA, web, TX).
  // The old fixed-gain alpha-beta diverged and fired BOOST on a desk.
  FlightSm sm; srand(99);
  uint32_t ms = 0; float maxVz = 0;
  for (int i = 0; i < 20000; i++) {
    int r = rand() % 100;
    ms += (r < 70) ? 20 + rand() % 30 : (r < 97) ? 80 + rand() % 80 : 600 + rand() % 2400;
    SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(0) + noise(4.0f);
    in.imuValid = true; in.accelG = 1.0f + noise(0.1f);
    TEST_ASSERT_EQUAL_MESSAGE((int)FlightState::Pad, (int)sm.update(in), "false launch with jittery dt");
    if (i > 50 && fabsf(sm.vzMps()) > maxVz) maxVz = fabsf(sm.vzMps());
  }
  TEST_ASSERT_TRUE_MESSAGE(maxVz < 8.0f, "vertical speed estimate blew up");
  TEST_ASSERT_FLOAT_WITHIN(1.5f, 0.0f, sm.relAltM());
}

void test_irregular_dt_flight_still_detected() {
  FlightSm sm; Sim s; srand(5); uint32_t ms = 0; FlightState st = FlightState::Pad; bool sawDescent = false;
  for (; ms < 20000; ms += 40) { SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(0) + noise(3); in.imuValid = true; in.accelG = 1; sm.update(in); }
  float simT = 0; uint32_t nextFeed = ms;
  for (int i = 0; i < 15000; i++) {
    s.step(0.02f); simT += 0.02f; ms += 20;
    if (ms < nextFeed) continue;
    nextFeed = ms + ((rand() % 100) < 80 ? 20 + rand() % 40 : 100 + rand() % 120);
    SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(s.alt) + noise(3); in.imuValid = true; in.accelG = s.accelG;
    st = sm.update(in);
    if (st == FlightState::Descent) sawDescent = true;
    if (st == FlightState::Landed) break;
  }
  TEST_ASSERT_TRUE(sawDescent);
  TEST_ASSERT_EQUAL((int)FlightState::Landed, (int)st);
}

void test_nan_and_spike_rejected() {
  FlightSm sm; uint32_t ms = 0;
  for (; ms < 10000; ms += 40) { SmInput in; in.nowMs = ms; in.baroValid = true; in.pressurePa = pressureAt(0); sm.update(in); }
  SmInput bad; bad.nowMs = ms += 40; bad.baroValid = true; bad.pressurePa = NAN; sm.update(bad);
  SmInput spike; spike.nowMs = ms += 40; spike.baroValid = true; spike.pressurePa = 30000; sm.update(spike);   // I2C glitch
  for (int i = 0; i < 50; i++) { SmInput in; in.nowMs = ms += 40; in.baroValid = true; in.pressurePa = pressureAt(0); sm.update(in); }
  TEST_ASSERT_EQUAL((int)FlightState::Pad, (int)sm.state());
  TEST_ASSERT_TRUE(isfinite(sm.relAltM()));
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, sm.relAltM());
}

// ---------------- attitude ----------------
static constexpr float D2R = 0.017453292f;

void test_madgwick_level_and_heading() {
  Madgwick m(0.3f);
  // level board, mag pointing north with downward inclination (NED-ish body: x fwd, y right, z down -> use accel up = +z)
  for (int i = 0; i < 2000; i++) m.update(0, 0, 0, 0, 0, 1, 0.2f, 0, -0.45f, 0.01f);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, m.rollDeg());
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, m.pitchDeg());
  float y = m.yawDeg(); if (y > 180) y -= 360;
  TEST_ASSERT_FLOAT_WITHIN(2.0f, 0.0f, y);
}

void test_madgwick_tilt_converges() {
  Madgwick m(0.3f);
  // roll 30 deg: gravity vector in body = (0, sin30, cos30)
  for (int i = 0; i < 3000; i++) m.updateImu(0, 0, 0, 0, sinf(30 * D2R), cosf(30 * D2R), 0.01f);
  TEST_ASSERT_FLOAT_WITHIN(1.5f, 30.0f, m.rollDeg());
  TEST_ASSERT_FLOAT_WITHIN(1.5f, 0.0f, m.pitchDeg());
}

void test_madgwick_gyro_integration() {
  Madgwick m(0.0f);                      // pure gyro integration
  m.initFrom(0, 0, 1, 0, 0, 0);
  for (int i = 0; i < 100; i++) m.updateImu(0, 0, 90 * D2R, 0, 0, 1, 0.01f);   // 90 deg/s about z for 1 s
  float y = m.yawDeg();
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 90.0f, y);
}

void test_initfrom_matches_tilt() {
  Madgwick m; m.initFrom(-sinf(20 * D2R), 0, cosf(20 * D2R), 0, 0, 0);   // pitch 20 deg nose up
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 20.0f, m.pitchDeg());
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 0.0f, m.rollDeg());
}

// Rocket frame. Accel = reaction to gravity (points UP in body frame when still).
static RocketAttitude settle(Axis nose, float ax, float ay, float az, float mx = 0, float my = 0, float mz = 0) {
  Madgwick m(0.5f); m.initFrom(ax, ay, az, mx, my, mz);
  for (int i = 0; i < 3000; i++) { if (mx || my || mz) m.update(0, 0, 0, ax, ay, az, mx, my, mz, 0.01f); else m.updateImu(0, 0, 0, ax, ay, az, 0.01f); }
  return rocketAttitude(m, nose, defaultFace(nose));
}

void test_rocket_vertical_and_horizontal() {
  // T-Beam top (+Y) up: nose vertical
  RocketAttitude r = settle(Axis::PY, 0, 9.81f, 0);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 90.0f, r.elevationDeg);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, r.tiltDeg);
  // board flat on its back (+Z up): nose (+Y) horizontal
  r = settle(Axis::PY, 0, 0, 9.81f);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 0.0f, r.elevationDeg);
  // upside down (top pointing at the ground)
  r = settle(Axis::PY, 0, -9.81f, 0);
  TEST_ASSERT_FLOAT_WITHIN(1.0f, -90.0f, r.elevationDeg);
  // 30 deg off vertical
  r = settle(Axis::PY, 0, 9.81f * cosf(30 * D2R), 9.81f * sinf(30 * D2R));
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 30.0f, r.tiltDeg);
}

void test_rocket_lean_direction_with_mag() {
  // Earth field: north horizontal + downward. Body frame: nose +Y; board tilted so the nose leans toward
  // magnetic north by 20 deg. Build body-frame accel/mag by rotating earth vectors with a known quaternion.
  // Rotation: start with nose up (body +Y = earth up), then tip the nose 20 deg toward north.
  // Use the filter itself: feed earth-consistent samples and check lean azimuth ~0 and tilt ~20.
  const float t = 20 * D2R;
  // body axes in earth (x north, y west, z up): +Y_body = (sin t, 0, cos t) ; +Z_body = (cos t, 0, -sin t) ; +X_body = Y x Z
  float Yb[3] = {sinf(t), 0, cosf(t)}, Zb[3] = {cosf(t), 0, -sinf(t)};
  float Xb[3] = {Yb[1] * Zb[2] - Yb[2] * Zb[1], Yb[2] * Zb[0] - Yb[0] * Zb[2], Yb[0] * Zb[1] - Yb[1] * Zb[0]};
  float up[3] = {0, 0, 1}, mag[3] = {0.2f, 0, -0.45f};
  auto dot = [](const float* a, const float* b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; };
  RocketAttitude r = settle(Axis::PY, dot(Xb, up), dot(Yb, up), dot(Zb, up), dot(Xb, mag), dot(Yb, mag), dot(Zb, mag));
  TEST_ASSERT_FLOAT_WITHIN(1.5f, 20.0f, r.tiltDeg);
  float lean = r.leanAzDeg > 180 ? r.leanAzDeg - 360 : r.leanAzDeg;
  TEST_ASSERT_FLOAT_WITHIN(3.0f, 0.0f, lean);
}

void test_rocket_spin_tracks_rotation_about_nose() {
  Madgwick m(0.0f); m.initFrom(0, 9.81f, 0, 0, 0, 0);       // nose (+Y) up, pure gyro afterwards
  float s0 = rocketAttitude(m, Axis::PY, Axis::PZ).spinDeg;
  for (int i = 0; i < 100; i++) m.updateImu(0, 90 * D2R, 0, 0, 9.81f, 0, 0.01f);   // spin 90 deg/s about +Y for 1 s
  float s1 = rocketAttitude(m, Axis::PY, Axis::PZ).spinDeg;
  float d = fmodf(s1 - s0 + 540.0f, 360.0f) - 180.0f;
  TEST_ASSERT_FLOAT_WITHIN(2.0f, 90.0f, fabsf(d));
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 90.0f, rocketAttitude(m, Axis::PY, Axis::PZ).elevationDeg);   // still vertical
}

void test_up_axis_detection() {
  TEST_ASSERT_EQUAL((int)Axis::PY, (int)upAxisFromAccel(-1.5f, 8.9f, 3.6f));   // measured on the bench
  TEST_ASSERT_EQUAL((int)Axis::NZ, (int)upAxisFromAccel(0.1f, 0.2f, -9.7f));
  Axis a; TEST_ASSERT_TRUE(parseAxis("-X", a)); TEST_ASSERT_EQUAL((int)Axis::NX, (int)a); TEST_ASSERT_FALSE(parseAxis("Q", a));
}

void test_magcal() {
  MagCal c;
  // ellipsoid centred at (10,-5,3) with radii (30,25,35)
  for (int i = 0; i < 360; i += 5) for (int j = -80; j <= 80; j += 20) {
    float th = i * D2R, ph = j * D2R;
    c.add(10 + 30 * cosf(ph) * cosf(th), -5 + 25 * cosf(ph) * sinf(th), 3 + 35 * sinf(ph));
  }
  TEST_ASSERT_TRUE(c.solve());
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 10.0f, c.offset[0]); TEST_ASSERT_FLOAT_WITHIN(1.0f, -5.0f, c.offset[1]);
  TEST_ASSERT_FLOAT_WITHIN(1.5f, 3.0f, c.offset[2]);
  float x = 40, y = -5, z = 3; c.apply(x, y, z);        // +x extreme -> radius ~ avg span
  TEST_ASSERT_FLOAT_WITHIN(1.5f, 30.0f, x);
  MagCal flat; flat.add(0, 0, 0); flat.add(0.01f, 0.01f, 0.01f);
  TEST_ASSERT_FALSE(flat.solve());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_full_flight_with_imu);
  RUN_TEST(test_full_flight_baro_only);
  RUN_TEST(test_noisy_pad_no_false_launch);
  RUN_TEST(test_pressure_step_door_slam_no_launch);
  RUN_TEST(test_elevator_no_launch);
  RUN_TEST(test_walk_bump_no_flight);
  RUN_TEST(test_gps_only_fallback);
  RUN_TEST(test_irregular_dt_stable_on_pad);
  RUN_TEST(test_irregular_dt_flight_still_detected);
  RUN_TEST(test_nan_and_spike_rejected);
  RUN_TEST(test_madgwick_level_and_heading);
  RUN_TEST(test_madgwick_tilt_converges);
  RUN_TEST(test_madgwick_gyro_integration);
  RUN_TEST(test_initfrom_matches_tilt);
  RUN_TEST(test_rocket_vertical_and_horizontal);
  RUN_TEST(test_rocket_lean_direction_with_mag);
  RUN_TEST(test_rocket_spin_tracks_rotation_about_nose);
  RUN_TEST(test_up_axis_detection);
  RUN_TEST(test_magcal);
  return UNITY_END();
}
