// Text exporters for TlmRec logs (CSV / KML / GPX). Streaming: call header(), then row() per record,
// then footer(). Pure C++, host-testable; each call writes into a caller buffer and returns bytes.
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "flog.h"

namespace flog {

enum class Format : uint8_t { Csv, Kml, Gpx };
const char* mimeType(Format f);
const char* extension(Format f);

// ISO-8601 UTC from unix seconds ("1970-01-01T00:00:00Z"). out >= 21 bytes.
void isoTime(uint32_t unixS, char* out, size_t n);

class Exporter {
 public:
  explicit Exporter(Format f, const char* title = "track") : f_(f), title_(title) {}
  size_t header(char* out, size_t n);
  // Records may be interleaved for several trackers; KML/GPX open a new track when the ID changes
  // (base log sorts by arrival, so the caller should export one tracker at a time for clean tracks).
  size_t row(const TlmRec& r, char* out, size_t n);
  size_t footer(char* out, size_t n);
  uint32_t rows() const { return rows_; }
 private:
  size_t openTrack(uint16_t id, char* out, size_t n);
  Format f_;
  const char* title_;
  bool inTrack_ = false;
  uint16_t curId_ = 0;
  uint32_t rows_ = 0;
};

// Convert unix time from GPS week + time-of-week (ms). leapSeconds = GPS-UTC (18 since 2017).
uint32_t gpsToUnix(uint16_t week, uint32_t towMs, uint8_t leapSeconds = 18);
// Unix seconds from a UTC calendar date/time (year >= 1970). Returns 0 for obviously invalid input.
uint32_t civilToUnix(uint16_t y, uint8_t mo, uint8_t d, uint8_t h, uint8_t mi, uint8_t s);

}  // namespace flog
