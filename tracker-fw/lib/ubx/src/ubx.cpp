#include "ubx.h"
#include <string.h>

namespace ubx {

static inline uint16_t u16(const uint8_t* p) { return (uint16_t)(p[0] | p[1] << 8); }
static inline uint32_t u32(const uint8_t* p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static inline int32_t i32(const uint8_t* p) { return (int32_t)u32(p); }
static inline void put16(uint8_t* p, uint16_t v) { p[0] = v; p[1] = v >> 8; }
static inline void put32(uint8_t* p, uint32_t v) { p[0] = v; p[1] = v >> 8; p[2] = v >> 16; p[3] = v >> 24; }

size_t frame(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t n, uint8_t* out) {
  out[0] = kSync1; out[1] = kSync2; out[2] = cls; out[3] = id; put16(out + 4, n);
  if (n) memcpy(out + 6, payload, n);
  uint8_t a = 0, b = 0;
  for (size_t i = 2; i < 6u + n; i++) { a += out[i]; b += a; }
  out[6 + n] = a; out[7 + n] = b;
  return 8u + n;
}

bool Parser::feed(uint8_t c) {
  switch (st_) {
    case 0: if (c == kSync1) st_ = 1; return false;
    case 1: st_ = c == kSync2 ? 2 : (c == kSync1 ? 1 : 0); return false;
    case 2: cls_ = c; ca_ = c; cb_ = c; st_ = 3; return false;
    case 3: id_ = c; ca_ += c; cb_ += ca_; st_ = 4; return false;
    case 4: len_ = c; ca_ += c; cb_ += ca_; st_ = 5; return false;
    case 5:
      len_ |= (uint16_t)c << 8; ca_ += c; cb_ += ca_; got_ = 0;
      if (len_ > kMaxPayload) { overlong_++; st_ = 0; return false; }
      st_ = len_ ? 6 : 7; return false;
    case 6:
      buf_[got_++] = c; ca_ += c; cb_ += ca_;
      if (got_ >= len_) st_ = 7;
      return false;
    case 7: rxa_ = c; st_ = 8; return false;
    case 8:
      st_ = 0;
      if (rxa_ == ca_ && c == cb_) return true;
      bad_++; return false;
  }
  st_ = 0; return false;
}

bool parsePvt(const uint8_t* p, uint16_t len, Pvt& o) {
  if (len < 92) return false;
  o.itowMs = u32(p + 0);
  o.year = u16(p + 4); o.month = p[6]; o.day = p[7]; o.hour = p[8]; o.minute = p[9]; o.second = p[10];
  uint8_t valid = p[11];
  o.dateValid = valid & 0x01; o.timeValid = valid & 0x02; o.fullyResolved = valid & 0x04;
  o.fixType = p[20];
  o.gnssFixOk = p[21] & 0x01;
  o.numSv = p[23];
  o.lonDeg = i32(p + 24) * 1e-7; o.latDeg = i32(p + 28) * 1e-7;
  o.altMslM = i32(p + 36) / 1000.0f;
  o.hAccM = u32(p + 40) / 1000.0f; o.vAccM = u32(p + 44) / 1000.0f;
  o.velN = i32(p + 48) / 1000.0f; o.velE = i32(p + 52) / 1000.0f; o.velD = i32(p + 56) / 1000.0f;
  o.gSpeed = i32(p + 60) / 1000.0f; o.headMotDeg = i32(p + 64) * 1e-5f;
  return true;
}

uint32_t unixTime(const Pvt& p) {
  if (!p.dateValid || !p.timeValid || p.year < 1970 || p.month < 1 || p.month > 12 || p.day < 1) return 0;
  // days from civil (Howard Hinnant)
  int y = p.year - (p.month <= 2); int era = y / 400; unsigned yoe = (unsigned)(y - era * 400);
  unsigned m = p.month; unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + p.day - 1;
  unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  int64_t days = (int64_t)era * 146097 + doe - 719468;
  return (uint32_t)(days * 86400 + p.hour * 3600 + p.minute * 60 + p.second);
}

uint16_t cfgPrtUart1(uint32_t baud, bool ubxOut, bool nmeaOut, uint8_t o[20]) {
  memset(o, 0, 20);
  o[0] = 1;                         // portID UART1
  put32(o + 4, 0x000008D0);         // mode: 8N1
  put32(o + 8, baud);
  put16(o + 12, 0x0003);            // inProtoMask: UBX + NMEA
  put16(o + 14, (ubxOut ? 1 : 0) | (nmeaOut ? 2 : 0));
  return 20;
}

uint16_t cfgNav5DynModel(uint8_t dyn, uint8_t o[36]) {
  memset(o, 0, 36);
  put16(o + 0, 0x0001);             // mask: dynModel only
  o[2] = dyn;
  return 36;
}

uint16_t cfgRate(uint16_t measMs, uint8_t o[6]) {
  put16(o + 0, measMs); put16(o + 2, 1); put16(o + 4, 1);   // navRate 1, timeRef GPS
  return 6;
}

uint16_t cfgMsgRate(uint8_t cls, uint8_t id, uint8_t rate, uint8_t o[3]) {
  o[0] = cls; o[1] = id; o[2] = rate;
  return 3;
}

uint16_t cfgSave(uint8_t o[13]) {
  memset(o, 0, 13);
  put32(o + 4, 0x0000FFFF);         // saveMask: all
  o[12] = 0x03;                     // devBBR | devFlash
  return 13;
}

uint16_t cfgNavx5AckAiding(bool on, uint8_t o[40]) {
  memset(o, 0, 40);
  put16(o + 0, 0x0002);             // version 2 (protocol 18+; the ZOE-M8Q ROM 3.01 is protocol 18)
  put16(o + 2, 0x0400);             // mask1: ackAid only
  o[17] = on ? 1 : 0;
  return 40;
}

uint16_t cfgSbasAutoScan(uint8_t o[8]) {
  memset(o, 0, 8);
  o[0] = 0x01;                      // mode: enabled, no testbed data
  o[1] = 0x07;                      // usage: range | diffCorr | integrity
  o[2] = 3;                         // maxSBAS: track up to 3 GEOs
  // scanmode2 / scanmode1 = 0: auto-scan every valid PRN (the M8 default list misses some current WAAS GEOs)
  return 8;
}

uint16_t mgaIniPosLlh(int32_t lat, int32_t lon, int32_t alt, uint32_t acc, uint8_t o[20]) {
  memset(o, 0, 20);
  o[0] = 0x01;                      // type POS_LLH, version 0
  put32(o + 4, (uint32_t)lat); put32(o + 8, (uint32_t)lon); put32(o + 12, (uint32_t)alt); put32(o + 16, acc);
  return 20;
}

}  // namespace ubx
