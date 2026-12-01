// Flight state machine (TR-09) + baro altitude/vertical-speed estimator. Pure C++, host-testable.
//   PAD -> BOOST -> COAST -> DESCENT -> LANDED
// Inputs (any subset may be invalid): baro pressure, IMU |accel| (g), GPS altitude + vertical speed.
// Primary: baro (fast, smooth). Launch: IMU accel OR baro climb. Apogee: baro vz <= 0 (GPS as backup).
#pragma once
#include <stdint.h>
#include "proto.h"

namespace flight {

struct SmConfig {
  float launchAccelG    = 2.5f;   // |a| above this (g) for launchAccelMs => BOOST
  uint32_t launchAccelMs = 100;
  float launchClimbMps  = 15.0f;  // OR baro vz above this for launchClimbMs (no-IMU path)
  uint32_t launchClimbMs = 500;
  float launchMinAltM   = 10.0f;  // must also be this high above pad (rejects pressure noise)
  float burnoutAccelG   = 1.2f;   // |a| below this => COAST (motor out)
  uint32_t maxBoostMs   = 6000;   // or COAST after this long regardless
  float apogeeVzMps     = 0.0f;   // vz <= this for apogeeMs => DESCENT
  uint32_t apogeeMs     = 600;
  float landedAltWindowM = 3.0f;   // alt stays within +/- this for landedMs => LANDED (i.e. < ~0.4 m/s sink)
  uint32_t landedMs     = 8000;
  // False-launch guard: an accel spike (bump, footstep, dropped on a table) starts BOOST, but a real flight
  // must also gain altitude. If maxAlt stays below minFlightAltM for confirmMs after "launch", or a
  // "flight" ends below minFlightAltM, the state machine returns to PAD instead of reporting LANDED.
  float minFlightAltM   = 15.0f;
  uint32_t confirmMs    = 3000;
};

// 1-D alpha-beta filter on baro altitude -> smoothed altitude + vertical speed
class BaroFilter {
 public:
  void reset() { init_ = false; }
  void update(float altM, float dt);
  bool ready() const { return init_; }
  float alt() const { return x_; }
  float vz() const { return v_; }
 private:
  bool init_ = false;
  float x_ = 0, v_ = 0;
  uint32_t outliers() const { return outliers_; }
  uint32_t resets() const { return resets_; }
  // Gains are defined for a nominal 40 ms step and re-derived per step from the actual dt, so the
  // filter stays stable when the sample interval jitters (loop stalls during LoRa TX / OLED I2C).
  // Gaps > kMaxGapS re-seed the filter instead of extrapolating.
  static constexpr float kAlpha = 0.5f, kBeta = 0.15f, kNominalDt = 0.04f, kMaxGapS = 0.5f;
  static constexpr float kMaxRateMps = 1500.0f;   // residuals implying faster motion are outliers
  float lastZ_ = 0;
  uint32_t outliers_ = 0, resets_ = 0;
};

struct SmInput {
  uint32_t nowMs = 0;
  bool  baroValid = false; float pressurePa = 0;
  bool  imuValid = false;  float accelG = 1.0f;         // |a| in g
  bool  gpsValid = false;  float gpsAltM = 0, gpsVzMps = 0;   // vz positive up
};

class FlightSm {
 public:
  explicit FlightSm(const SmConfig& c = SmConfig()) : c_(c) {}
  void reset();
  // Capture pad reference pressure (call while on the pad; averaged over calls until launch).
  void armPad() { padSum_ = 0; padN_ = 0; }
  proto::FlightState update(const SmInput& in);

  proto::FlightState state() const { return st_; }
  float padPressurePa() const { return padN_ ? (float)(padSum_ / padN_) : 0; }
  float relAltM() const { return relAlt_; }      // baro altitude above pad (or GPS-relative fallback)
  float vzMps() const { return vz_; }
  float maxAltM() const { return maxAlt_; }
  uint32_t stateSinceMs() const { return since_; }
  uint32_t falseLaunches() const { return falseLaunches_; }   // launches rejected by the altitude check
  const char* name() const;

 private:
  void go(proto::FlightState s, uint32_t now) { st_ = s; since_ = now; for (auto& c : cond_) c = 0; }
  // Independent debounce timers so two conditions in the same state don't reset each other.
  bool held(int timer, bool cond, uint32_t now, uint32_t ms);

  SmConfig c_;
  proto::FlightState st_ = proto::FlightState::Pad;
  uint32_t since_ = 0, lastMs_ = 0, launchMs_ = 0, falseLaunches_ = 0;
  uint32_t cond_[3] = {0, 0, 0};
  double padSum_ = 0; uint32_t padN_ = 0;
  float padGpsAlt_ = 0; bool padGpsSet_ = false;
  BaroFilter bf_;
  float relAlt_ = 0, vz_ = 0, maxAlt_ = 0, stableRef_ = 0;
};

const char* stateName(proto::FlightState s);

}  // namespace flight
