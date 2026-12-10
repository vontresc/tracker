#include "nav.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

namespace nav {

static constexpr double kFtPerM = 3.280839895;
static constexpr double kMPerMi = 1609.344;
static constexpr double kMphPerMps = 2.236936292;

const char* toString(Units u) { return u == Units::Metric ? "metric" : "imperial"; }

bool parseUnits(const char* s, Units& out) {
  if (!s) return false;
  if (!strcasecmp(s, "imperial") || !strcasecmp(s, "imp") || !strcasecmp(s, "ft")) { out = Units::Imperial; return true; }
  if (!strcasecmp(s, "metric") || !strcasecmp(s, "si") || !strcasecmp(s, "m")) { out = Units::Metric; return true; }
  return false;
}

void fmtDistance(double m, Units u, char* out, size_t n) {
  if (m < 0) m = -m;
  if (u == Units::Imperial) {
    double ft = m * kFtPerM;
    if (ft < 2640.0) snprintf(out, n, "%.0f ft", ft);
    else if (m / kMPerMi < 100.0) snprintf(out, n, "%.2f mi", m / kMPerMi);
    else snprintf(out, n, "%.0f mi", m / kMPerMi);
  } else {
    if (m < 1000.0) snprintf(out, n, "%.0f m", m);
    else if (m < 100000.0) snprintf(out, n, "%.2f km", m / 1000.0);
    else snprintf(out, n, "%.0f km", m / 1000.0);
  }
}

void fmtAltitude(double m, Units u, char* out, size_t n) {
  if (u == Units::Imperial) snprintf(out, n, "%.0f ft", m * kFtPerM);
  else snprintf(out, n, "%.0f m", m);
}

void fmtHeight(double m, Units u, char* out, size_t n) {
  double v = (u == Units::Imperial) ? m * kFtPerM : m;
  long r = lround(v);
  snprintf(out, n, "%+ld %s", r, u == Units::Imperial ? "ft" : "m");
}

void fmtSpeed(double mps, Units u, char* out, size_t n) {
  if (u == Units::Imperial) snprintf(out, n, "%.0f mph", mps * kMphPerMps);
  else snprintf(out, n, "%.1f m/s", mps);
}

double relativeBearing(double targetAzDeg, double headingDeg) {
  double d = fmod(targetAzDeg - headingDeg, 360.0);
  if (d > 180.0) d -= 360.0;
  if (d <= -180.0) d += 360.0;
  return d;
}

double radarScale(double maxM) {
  static const double kNice[] = {50, 100, 200, 500, 1e3, 2e3, 5e3, 1e4, 2e4, 5e4, 1e5, 2e5, 5e5};
  double want = maxM * 1.1;
  for (double v : kNice) if (v >= want) return v;
  return want;
}

const char* toString(PosMode m) {
  switch (m) { case PosMode::Auto: return "auto"; case PosMode::GpsOnly: return "gps"; case PosMode::FixedOnly: return "fixed"; }
  return "?";
}

const char* toString(PosSource s) {
  switch (s) {
    case PosSource::None: return "none"; case PosSource::GpsLive: return "gps";
    case PosSource::GpsStale: return "gps-stale"; case PosSource::Fixed: return "fixed";
  }
  return "?";
}

bool parseMode(const char* s, PosMode& out) {
  if (!s) return false;
  if (!strcasecmp(s, "auto")) { out = PosMode::Auto; return true; }
  if (!strcasecmp(s, "gps")) { out = PosMode::GpsOnly; return true; }
  if (!strcasecmp(s, "fixed")) { out = PosMode::FixedOnly; return true; }
  return false;
}

bool parseLatLonAlt(const char* s, double& lat, double& lon, double& alt) {
  if (!s) return false;
  char* end = nullptr;
  double a = strtod(s, &end); if (end == s) return false; s = end;
  double b = strtod(s, &end); if (end == s) return false; s = end;
  double c = strtod(s, &end); if (end == s) c = 0.0; else s = end;
  while (*s == ' ' || *s == '\t' || *s == '\r' || *s == '\n') s++;
  if (*s) return false;                                    // trailing junk
  if (!(a >= -90.0 && a <= 90.0) || !(b >= -180.0 && b <= 180.0)) return false;
  if (!(c > -1000.0 && c < 100000.0)) return false;
  lat = a; lon = b; alt = c;
  return true;
}

void BasePosition::updateGps(double lat, double lon, double alt, uint32_t nowMs) {
  gps_ = {lat, lon, alt}; gpsAt_ = nowMs; haveGps_ = true;
}

PosSource BasePosition::resolve(uint32_t nowMs, geo::Lla& out) const {
  bool live = haveGps_ && (uint32_t)(nowMs - gpsAt_) < kLiveMs;
  switch (mode_) {
    case PosMode::FixedOnly:
      if (haveFixed_) { out = fixed_; return PosSource::Fixed; }
      return PosSource::None;
    case PosMode::GpsOnly:
      if (live) { out = gps_; return PosSource::GpsLive; }
      if (haveGps_) { out = gps_; return PosSource::GpsStale; }
      return PosSource::None;
    case PosMode::Auto:
    default:
      if (live) { out = gps_; return PosSource::GpsLive; }
      if (haveFixed_) { out = fixed_; return PosSource::Fixed; }
      if (haveGps_) { out = gps_; return PosSource::GpsStale; }
      return PosSource::None;
  }
}

}  // namespace nav
