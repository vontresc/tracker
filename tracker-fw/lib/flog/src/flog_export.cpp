#include "flog_export.h"
#include <stdio.h>

namespace flog {

const char* mimeType(Format f) {
  switch (f) {
    case Format::Csv: return "text/csv";
    case Format::Kml: return "application/vnd.google-earth.kml+xml";
    case Format::Gpx: return "application/gpx+xml";
  }
  return "application/octet-stream";
}
const char* extension(Format f) { return f == Format::Csv ? "csv" : f == Format::Kml ? "kml" : "gpx"; }

void isoTime(uint32_t t, char* out, size_t n) {
  // civil-from-days (Howard Hinnant), valid for 1970..2106
  uint32_t days = t / 86400, sod = t % 86400;
  int64_t z = (int64_t)days + 719468;
  int64_t era = z / 146097;
  uint32_t doe = (uint32_t)(z - era * 146097);
  uint32_t yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  int64_t y = (int64_t)yoe + era * 400;
  uint32_t doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  uint32_t mp = (5 * doy + 2) / 153;
  uint32_t d = doy - (153 * mp + 2) / 5 + 1;
  uint32_t m = mp < 10 ? mp + 3 : mp - 9;
  if (m <= 2) y++;
  snprintf(out, n, "%04d-%02u-%02uT%02u:%02u:%02uZ", (int)y, m, d, sod / 3600, (sod / 60) % 60, sod % 60);
}

uint32_t gpsToUnix(uint16_t week, uint32_t towMs, uint8_t leap) {
  return 315964800u + week * 604800u + towMs / 1000u - leap;   // GPS epoch 1980-01-06
}

uint32_t civilToUnix(uint16_t y, uint8_t mo, uint8_t d, uint8_t h, uint8_t mi, uint8_t sec) {
  if (y < 1970 || mo < 1 || mo > 12 || d < 1 || d > 31 || h > 23 || mi > 59 || sec > 60) return 0;
  int64_t yy = (int64_t)y - (mo <= 2);
  int64_t era = yy / 400;
  uint32_t yoe = (uint32_t)(yy - era * 400);
  uint32_t doy = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  uint32_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  int64_t days = era * 146097 + (int64_t)doe - 719468;
  return (uint32_t)(days * 86400 + h * 3600 + mi * 60 + sec);
}

size_t Exporter::header(char* o, size_t n) {
  switch (f_) {
    case Format::Csv:
      return snprintf(o, n, "time_utc,uptime_ms,tracker,pkt_seq,state,fix,sats,lat,lon,alt_msl_m,"
                            "vel_n,vel_e,vel_d,pressure_pa,temp_c,batt_v,rssi_dbm,snr_db\n");
    case Format::Kml:
      return snprintf(o, n, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<kml xmlns=\"http://www.opengis.net/kml/2.2\">"
                            "<Document><name>%s</name>\n", title_);
    case Format::Gpx:
      return snprintf(o, n, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<gpx version=\"1.1\" creator=\"rocket-tracker\" "
                            "xmlns=\"http://www.topografix.com/GPX/1/1\"><metadata><name>%s</name></metadata>\n", title_);
  }
  return 0;
}

size_t Exporter::openTrack(uint16_t id, char* o, size_t n) {
  size_t w = 0;
  if (inTrack_) {
    w += snprintf(o, n, f_ == Format::Kml ? "</coordinates></LineString></Placemark>\n" : "</trkseg></trk>\n");
  }
  inTrack_ = true; curId_ = id;
  if (f_ == Format::Kml)
    w += snprintf(o + w, n - w, "<Placemark><name>Tracker %04X</name><LineString><altitudeMode>absolute</altitudeMode><coordinates>", id);
  else
    w += snprintf(o + w, n - w, "<trk><name>Tracker %04X</name><trkseg>\n", id);
  return w;
}

size_t Exporter::row(const TlmRec& r, char* o, size_t n) {
  bool fix = r.flags & 0x01;
  if (f_ != Format::Csv && !fix) return 0;            // tracks only contain fixed points
  rows_++;
  char t[24] = "";
  if (r.unixS) isoTime(r.unixS, t, sizeof t);
  double lat = r.lat_e7 / 1e7, lon = r.lon_e7 / 1e7, alt = r.altMsl_cm / 100.0;
  switch (f_) {
    case Format::Csv:
      return snprintf(o, n, "%s,%lu,%04X,%u,%u,%d,%u,%.7f,%.7f,%.2f,%.2f,%.2f,%.2f,%lu,%.2f,%.3f,%d,%.2f\n", t,
                      (unsigned long)r.uptimeMs, r.trackerId, r.pktSeq, (unsigned)(r.flags >> 5), fix ? 1 : 0, r.sats,
                      lat, lon, alt, r.velN_cms / 100.0, r.velE_cms / 100.0, r.velD_cms / 100.0,
                      (unsigned long)r.pressurePa, r.temp_c100 / 100.0, r.battMv / 1000.0, r.rssi, r.snr_q4 / 4.0);
    case Format::Kml: {
      size_t w = (!inTrack_ || r.trackerId != curId_) ? openTrack(r.trackerId, o, n) : 0;
      return w + snprintf(o + w, n - w, "%.7f,%.7f,%.2f ", lon, lat, alt);
    }
    case Format::Gpx: {
      size_t w = (!inTrack_ || r.trackerId != curId_) ? openTrack(r.trackerId, o, n) : 0;
      if (r.unixS)
        return w + snprintf(o + w, n - w, "<trkpt lat=\"%.7f\" lon=\"%.7f\"><ele>%.2f</ele><time>%s</time></trkpt>\n", lat, lon, alt, t);
      return w + snprintf(o + w, n - w, "<trkpt lat=\"%.7f\" lon=\"%.7f\"><ele>%.2f</ele></trkpt>\n", lat, lon, alt);
    }
  }
  return 0;
}

size_t Exporter::footer(char* o, size_t n) {
  size_t w = 0;
  if (inTrack_) w += snprintf(o, n, f_ == Format::Kml ? "</coordinates></LineString></Placemark>\n" : "</trkseg></trk>\n");
  inTrack_ = false;
  if (f_ == Format::Kml) w += snprintf(o + w, n - w, "</Document></kml>\n");
  if (f_ == Format::Gpx) w += snprintf(o + w, n - w, "</gpx>\n");
  return w;
}

}  // namespace flog
