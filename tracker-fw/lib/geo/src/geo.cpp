#include "geo.h"
#include <math.h>

namespace geo {

static constexpr double kA = 6378137.0;              // WGS-84 semi-major axis
static constexpr double kF = 1.0 / 298.257223563;
static constexpr double kE2 = kF * (2.0 - kF);
static constexpr double kR = 6371008.8;              // mean Earth radius
static constexpr double kDeg = M_PI / 180.0;

Ecef toEcef(const Lla& p) {
  double lat = p.latDeg * kDeg, lon = p.lonDeg * kDeg;
  double s = sin(lat), c = cos(lat);
  double N = kA / sqrt(1.0 - kE2 * s * s);
  return {(N + p.altM) * c * cos(lon), (N + p.altM) * c * sin(lon), (N * (1.0 - kE2) + p.altM) * s};
}

Enu ecefToEnu(const Ecef& t, const Lla& o) {
  Ecef oe = toEcef(o);
  double dx = t.x - oe.x, dy = t.y - oe.y, dz = t.z - oe.z;
  double lat = o.latDeg * kDeg, lon = o.lonDeg * kDeg;
  double sl = sin(lat), cl = cos(lat), so = sin(lon), co = cos(lon);
  return {-so * dx + co * dy,
          -sl * co * dx - sl * so * dy + cl * dz,
           cl * co * dx + cl * so * dy + sl * dz};
}

double haversineM(double lat1, double lon1, double lat2, double lon2) {
  double p1 = lat1 * kDeg, p2 = lat2 * kDeg, dp = (lat2 - lat1) * kDeg, dl = (lon2 - lon1) * kDeg;
  double a = sin(dp / 2) * sin(dp / 2) + cos(p1) * cos(p2) * sin(dl / 2) * sin(dl / 2);
  return 2.0 * kR * atan2(sqrt(a), sqrt(1.0 - a));
}

Look look(const Lla& observer, const Lla& target) {
  Look r;
  r.enu = ecefToEnu(toEcef(target), observer);
  double horiz = sqrt(r.enu.e * r.enu.e + r.enu.n * r.enu.n);
  r.slantM = sqrt(horiz * horiz + r.enu.u * r.enu.u);
  double az = atan2(r.enu.e, r.enu.n) / kDeg;
  r.azimuthDeg = az < 0 ? az + 360.0 : az;
  r.elevationDeg = (r.slantM < 1e-6) ? 0.0 : atan2(r.enu.u, horiz) / kDeg;
  r.groundM = haversineM(observer.latDeg, observer.lonDeg, target.latDeg, target.lonDeg);
  if (horiz < 1e-6) r.azimuthDeg = 0.0;
  return r;
}

double baroAltitudeM(double pressurePa, double refPa) {
  if (pressurePa <= 0 || refPa <= 0) return 0;
  return 44330.0 * (1.0 - pow(pressurePa / refPa, 1.0 / 5.255));
}

const char* compassPoint(double az) {
  static const char* pts[16] = {"N","NNE","NE","ENE","E","ESE","SE","SSE",
                                "S","SSW","SW","WSW","W","WNW","NW","NNW"};
  double a = fmod(az, 360.0); if (a < 0) a += 360.0;
  return pts[(int)((a + 11.25) / 22.5) % 16];
}

}  // namespace geo
