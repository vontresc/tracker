// NMEA sky view for the base GPS status card: per-satellite signal from $xxGSV and which satellites the
// receiver uses from $xxGSA. Fed byte by byte alongside TinyGPSPlus (which ignores these sentences).
// Pure C++, host-testable. Satellite ids carry the constellation: 'G' GPS, 'R' GLONASS, 'B' BeiDou,
// 'E' Galileo, 'Q' QZSS (same letters as the WisBlock's u-blox report, so the web card treats both alike).
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace nav {

struct SkySat { char sys; uint16_t prn; int8_t el; uint8_t cno; bool used; };

class NmeaSky {
 public:
  static constexpr int kMax = 40;
  // Feed one character. Returns true when a sentence it handles completed with a valid checksum.
  bool feed(char c);
  // Satellites heard recently (signal > 0 dB-Hz, seen within maxAgeMs of `nowMs`). Returns count.
  int list(SkySat* out, int max, uint32_t nowMs, uint32_t maxAgeMs = 5000) const;
  void setClock(uint32_t nowMs) { now_ = nowMs; }   // timestamp used for satellites updated by feed()
  uint32_t badChecksums() const { return bad_; }

 private:
  struct Slot { SkySat s; uint32_t seenMs, usedMs; };
  void sentence();
  Slot* find(char sys, uint16_t prn, bool create);
  char buf_[96];
  uint8_t n_ = 0;
  bool in_ = false;
  Slot sat_[kMax] = {};
  int count_ = 0;
  uint32_t now_ = 0, bad_ = 0;
};

}  // namespace nav
