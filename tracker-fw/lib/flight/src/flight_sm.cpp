#include "flight_sm.h"
#include <math.h>
#include "geo.h"

namespace flight {

const char* stateName(proto::FlightState s) {
  switch (s) {
    case proto::FlightState::Pad: return "PAD";
    case proto::FlightState::Boost: return "BOOST";
    case proto::FlightState::Coast: return "COAST";
    case proto::FlightState::Descent: return "DESCENT";
    case proto::FlightState::Landed: return "LANDED";
    default: return "?";
  }
}
const char* FlightSm::name() const { return stateName(st_); }

void BaroFilter::update(float alt, float dt) {
  if (!isfinite(alt)) { outliers_++; return; }
  if (!init_) { x_ = lastZ_ = alt; v_ = 0; init_ = true; return; }
  if (dt <= 0.0f) return;
  if (dt > kMaxGapS) {                         // stall: re-seed from the raw measurement, finite-difference v
    float v = (alt - lastZ_) / dt;
    v_ = fmaxf(-kMaxRateMps, fminf(kMaxRateMps, v));
    x_ = lastZ_ = alt; resets_++;
    return;
  }
  float xp = x_ + v_ * dt;
  float r = alt - xp;
  if (fabsf(r) > kMaxRateMps * dt + 5.0f) { outliers_++; x_ = xp; return; }   // physically impossible jump
  // Equivalent per-step gains for this dt (gains scale with dt/nominal, capped < 1 for stability).
  float k = dt / kNominalDt;
  float a = 1.0f - powf(1.0f - kAlpha, k);
  float b = fminf(kBeta * k, 0.9f * (4.0f - 2.0f * a) * 0.5f);
  x_ = xp + a * r;
  v_ = v_ + (b / dt) * r;
  lastZ_ = alt;
}

void FlightSm::reset() {
  st_ = proto::FlightState::Pad; since_ = lastMs_ = 0; for (auto& c : cond_) c = 0;
  padSum_ = 0; padN_ = 0; padGpsSet_ = false; bf_.reset();
  relAlt_ = vz_ = maxAlt_ = stableRef_ = 0; launchMs_ = 0;
}

bool FlightSm::held(int t, bool cond, uint32_t now, uint32_t ms) {
  if (!cond) { cond_[t] = 0; return false; }
  if (!cond_[t]) cond_[t] = now ? now : 1;
  return now - cond_[t] >= ms;
}

proto::FlightState FlightSm::update(const SmInput& in) {
  float dt = lastMs_ ? (in.nowMs - lastMs_) / 1000.0f : 0.0f;
  lastMs_ = in.nowMs;

  // --- pad reference (only while on the pad) ---
  // Pad reference only from quiescent samples: once the filtered vertical speed or height above the
  // reference shows real motion, freeze it (otherwise a climbing rocket drags its own reference up).
  bool quiet = !bf_.ready() || (fabsf(bf_.vz()) < 2.0f && fabsf(relAlt_) < 5.0f);
  if (st_ == proto::FlightState::Pad && quiet) {
    if (in.baroValid) {
      // Rolling average that tracks slow weather drift: cap N so the newest 200 samples dominate.
      if (padN_ >= 200) { padSum_ = padSum_ / padN_ * 199; padN_ = 199; }
      padSum_ += in.pressurePa; padN_++;
    }
    if (in.gpsValid && (!padGpsSet_ || fabsf(in.gpsVzMps) < 2.0f)) {
      padGpsAlt_ = padGpsSet_ ? 0.98f * padGpsAlt_ + 0.02f * in.gpsAltM : in.gpsAltM; padGpsSet_ = true;
    }
  }

  // --- altitude / vertical speed ---
  bool haveAlt = false;
  if (in.baroValid && padN_) {
    bf_.update((float)geo::baroAltitudeM(in.pressurePa, padPressurePa()), dt);
    relAlt_ = bf_.alt(); vz_ = bf_.vz(); haveAlt = true;
  } else if (in.gpsValid && padGpsSet_) {
    relAlt_ = in.gpsAltM - padGpsAlt_; vz_ = in.gpsVzMps; haveAlt = true;
  }
  if (!haveAlt) return st_;
  if (relAlt_ > maxAlt_) maxAlt_ = relAlt_;
  uint32_t now = in.nowMs;

  // False launch: in BOOST/COAST/DESCENT but never got meaningfully off the ground -> back to PAD.
  if ((st_ == proto::FlightState::Boost || st_ == proto::FlightState::Coast || st_ == proto::FlightState::Descent) &&
      now - launchMs_ > c_.confirmMs && maxAlt_ < c_.minFlightAltM) {
    falseLaunches_++;
    maxAlt_ = 0;
    go(proto::FlightState::Pad, now);
    return st_;
  }

  switch (st_) {
    case proto::FlightState::Pad: {
      bool accelLaunch = in.imuValid && in.accelG > c_.launchAccelG;
      bool climbLaunch = vz_ > c_.launchClimbMps && relAlt_ > c_.launchMinAltM;
      bool a = held(0, accelLaunch, now, c_.launchAccelMs);
      bool b = held(1, climbLaunch, now, c_.launchClimbMs);   // baro/GPS climb path (works without IMU)
      if (a || b) {
        maxAlt_ = relAlt_; launchMs_ = now;
        go(proto::FlightState::Boost, now);
      }
      break;
    }
    case proto::FlightState::Boost: {
      bool burnout = in.imuValid ? in.accelG < c_.burnoutAccelG : false;
      if ((in.imuValid && held(0, burnout, now, 100)) || now - since_ > c_.maxBoostMs ||
          (vz_ <= c_.apogeeVzMps && now - since_ > 500))
        go(proto::FlightState::Coast, now);
      break;
    }
    case proto::FlightState::Coast:
      if (held(0, vz_ <= c_.apogeeVzMps, now, c_.apogeeMs)) go(proto::FlightState::Descent, now);
      break;
    case proto::FlightState::Descent: {
      // Landed = altitude stays inside a +/-window for landedMs. (Instantaneous vz is too noisy on the
      // ground at high sample rates; a descent of >= landedAltWindowM*1000/landedMs m/s always breaks the window.)
      if (!cond_[0] || fabsf(relAlt_ - stableRef_) > c_.landedAltWindowM) { stableRef_ = relAlt_; cond_[0] = now ? now : 1; }
      if (now - cond_[0] >= c_.landedMs) go(proto::FlightState::Landed, now);
      break;
    }
    case proto::FlightState::Landed:
    default:
      break;
  }
  return st_;
}

}  // namespace flight
