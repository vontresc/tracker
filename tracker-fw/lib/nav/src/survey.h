// Base-position survey: average GNSS fixes taken while the signal is good, then hold the result as the
// fixed base position. A stationary base under a roof drifts by tens to hundreds of metres (2026-12-09:
// ~150 m and 100-200 m of altitude on the T-Echo), so one "pos here" snapshot can land anywhere on that
// wander; the mean of a few minutes of good epochs is far steadier. Pure C++, host-testable.
#pragma once
#include <math.h>
#include <stdint.h>

namespace nav {

// Epoch acceptance: enough satellites, low HDOP, and (when the receiver reports it) a small error estimate.
struct SurveyGate { uint8_t minSats = 7; float maxHdop = 2.0f; float maxAccM = 8.0f; };

class Survey {
 public:
  void start(uint32_t durationS, uint32_t nowMs, SurveyGate g = SurveyGate()) {
    *this = Survey(); dur_ = durationS * 1000; t0_ = nowMs; gate_ = g; on_ = true;
  }
  void stop() { on_ = false; }
  bool running() const { return on_; }
  // One GNSS epoch. accM < 0 = unknown (then only sats + HDOP gate). Returns true when the survey finished.
  bool add(double lat, double lon, double alt, uint8_t sats, float hdop, float accM, uint32_t nowMs) {
    if (!on_) return false;
    seen_++;
    bool good = sats >= gate_.minSats && hdop > 0 && hdop <= gate_.maxHdop && (accM < 0 || accM <= gate_.maxAccM);
    if (good) {
      if (!n_) { lat0_ = lat; lon0_ = lon; }
      double dn = (lat - lat0_) * 111320.0, de = (lon - lon0_) * 111320.0 * cos(lat0_ * M_PI / 180.0);
      n_++; sn_ += dn; se_ += de; snn_ += dn * dn; see_ += de * de; sa_ += alt; saa_ += alt * alt;
    }
    if (nowMs - t0_ >= dur_) { on_ = false; return true; }
    return false;
  }
  uint32_t used() const { return n_; }
  uint32_t seen() const { return seen_; }
  uint32_t elapsedS(uint32_t nowMs) const { return (nowMs - t0_) / 1000; }
  uint32_t durationS() const { return dur_ / 1000; }
  bool ok(uint32_t minEpochs = 60) const { return n_ >= minEpochs; }
  double lat() const { return n_ ? lat0_ + (sn_ / n_) / 111320.0 : 0; }
  double lon() const { return n_ ? lon0_ + (se_ / n_) / (111320.0 * cos(lat0_ * M_PI / 180.0)) : 0; }
  double alt() const { return n_ ? sa_ / n_ : 0; }
  // 1-sigma scatter of the accepted epochs (m): how much the position wandered during the survey.
  double sigmaH() const {
    if (n_ < 2) return 0;
    double mn = sn_ / n_, me = se_ / n_;
    return sqrt(fmax(0.0, snn_ / n_ - mn * mn + see_ / n_ - me * me));
  }
  double sigmaV() const { if (n_ < 2) return 0; double m = sa_ / n_; return sqrt(fmax(0.0, saa_ / n_ - m * m)); }

 private:
  bool on_ = false;
  SurveyGate gate_;
  uint32_t dur_ = 0, t0_ = 0, n_ = 0, seen_ = 0;
  double lat0_ = 0, lon0_ = 0, sn_ = 0, se_ = 0, snn_ = 0, see_ = 0, sa_ = 0, saa_ = 0;
};

}  // namespace nav
