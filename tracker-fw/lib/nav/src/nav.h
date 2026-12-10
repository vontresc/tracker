// Base-station navigation helpers: unit formatting (BS-14) and base-position selection (BS-02).
// Pure C++, host-testable.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "geo.h"

namespace nav {

// ---------------- units (BS-14) ----------------
enum class Units : uint8_t { Imperial = 0, Metric = 1 };
const char* toString(Units u);
bool parseUnits(const char* s, Units& out);

// Imperial: < 0.5 mi -> "1234 ft", else "1.23 mi" (>= 100 mi -> "123 mi").
// Metric:   < 1 km   -> "850 m",   else "1.23 km" (>= 100 km -> "123 km").
void fmtDistance(double meters, Units u, char* out, size_t n);
void fmtAltitude(double meters, Units u, char* out, size_t n);   // "1234 ft" / "376 m"
void fmtHeight(double meters, Units u, char* out, size_t n);     // signed: "+12 ft" / "-3 m"
void fmtSpeed(double mps, Units u, char* out, size_t n);         // "12 mph" / "5.4 m/s"

// ---------------- handheld guidance (T-Echo base) ----------------
// Signed turn from the walker's heading to the target bearing, -180..+180 (+ = turn right).
double relativeBearing(double targetAzDeg, double headingDeg);
// Radar ring scale: the first "nice" distance (50 m, 100 m, 200 m, 500 m, 1 km, ...) >= 1.1 * maxM.
double radarScale(double maxM);

// ---------------- base position (BS-02) ----------------
enum class PosMode : uint8_t { Auto = 0, GpsOnly = 1, FixedOnly = 2 };
enum class PosSource : uint8_t { None = 0, GpsLive = 1, GpsStale = 2, Fixed = 3 };
const char* toString(PosMode m);
const char* toString(PosSource s);
bool parseMode(const char* s, PosMode& out);

// Parses "lat lon [alt]" (decimal degrees, metres). Validates ranges.
bool parseLatLonAlt(const char* s, double& lat, double& lon, double& alt);

class BasePosition {
 public:
  static constexpr uint32_t kLiveMs = 5000;   // GPS fix older than this is "stale"

  void setMode(PosMode m) { mode_ = m; }
  PosMode mode() const { return mode_; }

  void updateGps(double lat, double lon, double alt, uint32_t nowMs);
  bool hasGps() const { return haveGps_; }
  geo::Lla lastGps() const { return gps_; }
  uint32_t gpsAgeMs(uint32_t nowMs) const { return haveGps_ ? nowMs - gpsAt_ : UINT32_MAX; }

  void setFixed(double lat, double lon, double alt) { fixed_ = {lat, lon, alt}; haveFixed_ = true; }
  void clearFixed() { haveFixed_ = false; }
  bool hasFixed() const { return haveFixed_; }
  geo::Lla fixed() const { return fixed_; }

  // Auto:      live GPS > fixed > stale GPS > none
  // GpsOnly:   live GPS > stale GPS > none
  // FixedOnly: fixed > none
  PosSource resolve(uint32_t nowMs, geo::Lla& out) const;

 private:
  PosMode  mode_ = PosMode::Auto;
  bool     haveGps_ = false, haveFixed_ = false;
  geo::Lla gps_{0, 0, 0}, fixed_{0, 0, 0};
  uint32_t gpsAt_ = 0;
};

}  // namespace nav
