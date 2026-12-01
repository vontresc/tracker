// Geodesy helpers (WGS-84). Pure C++, host-testable.
#pragma once

namespace geo {

struct Lla { double latDeg, lonDeg, altM; };
struct Ecef { double x, y, z; };
struct Enu { double e, n, u; };

struct Look {
  double azimuthDeg;     // 0..360 true, clockwise from north
  double elevationDeg;   // -90..90
  double slantM;         // straight-line range
  double groundM;        // great-circle surface distance
  Enu    enu;            // target relative to observer
};

Ecef toEcef(const Lla& p);
Enu  ecefToEnu(const Ecef& target, const Lla& observer);
Look look(const Lla& observer, const Lla& target);
double haversineM(double lat1, double lon1, double lat2, double lon2);

// Barometric altitude from pressure (ISA). refPa = sea level (101325) or a pad reference.
double baroAltitudeM(double pressurePa, double refPa = 101325.0);

// 16-point compass label for an azimuth ("N", "NNE", ...).
const char* compassPoint(double azDeg);

}  // namespace geo
