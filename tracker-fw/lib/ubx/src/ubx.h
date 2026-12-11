// Minimal u-blox UBX driver for M8-generation receivers (RAK12500 / ZOE-M8Q, protocol 15-23).
// The SparkFun GNSS v3 library probes with CFG-VALGET, which M8 firmware (ROM CORE 3.01) ignores, so
// begin() never succeeds there. This uses the legacy CFG-PRT / CFG-NAV5 / CFG-RATE / CFG-MSG messages
// that every M8 supports, and parses NAV-PVT. Pure C++ (transport supplied by the caller): host-testable.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace ubx {

constexpr uint8_t kSync1 = 0xB5, kSync2 = 0x62;
constexpr uint8_t kClsNav = 0x01, kClsAck = 0x05, kClsCfg = 0x06, kClsMon = 0x0A, kClsMga = 0x13;
constexpr uint8_t kIdPvt = 0x07, kIdAck = 0x01, kIdNak = 0x00;
constexpr uint8_t kIdPrt = 0x00, kIdMsg = 0x01, kIdRst = 0x04, kIdRate = 0x08, kIdCfg = 0x09, kIdNav5 = 0x24;
constexpr uint8_t kIdVer = 0x04, kIdHw = 0x09, kIdSat = 0x35;   // MON-VER, MON-HW, NAV-SAT
constexpr uint8_t kIdNavx5 = 0x23, kIdSbas = 0x16;                               // CFG-NAVX5
constexpr uint8_t kIdMgaIni = 0x40, kIdMgaAck = 0x60, kIdMgaDbd = 0x80;   // MGA-INI-*, MGA-ACK, MGA-DBD
constexpr uint16_t kMaxPayload = 8 + 12 * 40;   // NAV-SAT with up to 40 satellites (diagnostics); NAV-PVT is 92

// Fletcher-8 over class, id, length and payload. Writes the frame into out (needs n + 8 bytes).
size_t frame(uint8_t cls, uint8_t id, const uint8_t* payload, uint16_t n, uint8_t* out);

// Streaming parser: feed bytes, it reports each complete, checksum-valid frame.
class Parser {
 public:
  // Returns true when a frame completed on this byte; then cls()/id()/payload()/len() are valid.
  bool feed(uint8_t c);
  uint8_t cls() const { return cls_; }
  uint8_t id() const { return id_; }
  uint16_t len() const { return len_; }
  const uint8_t* payload() const { return buf_; }
  uint32_t badChecksums() const { return bad_; }
  uint32_t overlong() const { return overlong_; }
 private:
  uint8_t st_ = 0, cls_ = 0, id_ = 0, ca_ = 0, cb_ = 0, rxa_ = 0;
  uint16_t len_ = 0, got_ = 0;
  uint8_t buf_[kMaxPayload];
  uint32_t bad_ = 0, overlong_ = 0;
};

// NAV-PVT (92 bytes), engineering units.
struct Pvt {
  uint32_t itowMs = 0;
  uint16_t year = 0; uint8_t month = 0, day = 0, hour = 0, minute = 0, second = 0;
  bool dateValid = false, timeValid = false, fullyResolved = false;
  uint8_t fixType = 0;        // 0 none, 2 2D, 3 3D, 4 GNSS+DR
  bool gnssFixOk = false;
  uint8_t numSv = 0;
  double latDeg = 0, lonDeg = 0;
  float altMslM = 0, hAccM = 0, vAccM = 0;
  float velN = 0, velE = 0, velD = 0;   // m/s NED
  float gSpeed = 0, headMotDeg = 0;
};
bool parsePvt(const uint8_t* p, uint16_t len, Pvt& out);

// Fix debounce. Right after the first fix the M8 can alternate solution epochs with "no fix, 0 SV" epochs
// for several seconds (seen 2026-12-11: 6 single-epoch drops in the first 6 s at 2 Hz). FixFilter holds the
// last good fix through up to `maxHold` consecutive no-fix epochs; a longer outage is reported as lost.
class FixFilter {
 public:
  explicit FixFilter(uint8_t maxHold = 1) : maxHold_(maxHold) {}
  // Returns the PVT to use for this epoch: the new one, or the held last good fix.
  const Pvt& update(const Pvt& p) {
    bool ok = (p.fixType == 3 || p.fixType == 4) && p.gnssFixOk;
    if (ok) { good_ = p; have_ = true; miss_ = 0; out_ = p; return out_; }
    if (have_ && miss_ < maxHold_) {   // hold: keep the good solution, take the fresh time fields
      miss_++; held_++;
      out_ = good_;
      out_.itowMs = p.itowMs; out_.year = p.year; out_.month = p.month; out_.day = p.day;
      out_.hour = p.hour; out_.minute = p.minute; out_.second = p.second;
      out_.dateValid = p.dateValid; out_.timeValid = p.timeValid; out_.fullyResolved = p.fullyResolved;
      return out_;
    }
    have_ = false; out_ = p; return out_;
  }
  uint32_t held() const { return held_; }   // epochs bridged since boot (diagnostics)
 private:
  uint8_t maxHold_, miss_ = 0;
  bool have_ = false;
  uint32_t held_ = 0;
  Pvt good_, out_;
};

// Unix seconds from the PVT date/time (0 if not valid).
uint32_t unixTime(const Pvt& p);

// Payload builders (return payload length; caller frames + sends).
uint16_t cfgPrtUart1(uint32_t baud, bool ubxOut, bool nmeaOut, uint8_t out[20]);   // in = UBX+NMEA
uint16_t cfgNav5DynModel(uint8_t dynModel, uint8_t out[36]);                        // mask = dyn only
uint16_t cfgRate(uint16_t measMs, uint8_t out[6]);                                  // navRate 1, GPS time
uint16_t cfgMsgRate(uint8_t cls, uint8_t id, uint8_t ratePerPort, uint8_t out[3]);  // current port
uint16_t cfgSave(uint8_t out[13]);                                                  // save all to BBR+flash
uint16_t cfgNavx5AckAiding(bool on, uint8_t out[40]);
uint16_t cfgSbasAutoScan(uint8_t out[8]);   // SBAS on, ranging + corrections + integrity, search all valid PRNs   // CFG-NAVX5 v2: MGA-ACK for every assistance message
uint16_t mgaIniPosLlh(int32_t lat_e7, int32_t lon_e7, int32_t alt_cm, uint32_t acc_cm, uint8_t out[20]);

}  // namespace ubx
