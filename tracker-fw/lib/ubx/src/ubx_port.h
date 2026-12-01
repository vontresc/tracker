// Arduino transport for lib/ubx: send UBX frames on a Stream and wait for ACK / replies,
// while handing NAV-PVT frames that arrive in between to the caller.
#pragma once
#if !defined(NATIVE_TEST)
#include <Arduino.h>
#include "ubx.h"

namespace ubx {

class Port {
 public:
  void begin(Stream& s) { s_ = &s; }

  void send(uint8_t cls, uint8_t id, const uint8_t* pl, uint16_t n) {
    uint8_t f[kMaxPayload + 8];
    size_t len = frame(cls, id, pl, n, f);
    s_->write(f, len); s_->flush();
  }

  // Wait for a frame of cls/id (copies payload if out != nullptr). Returns payload length or -1.
  int waitFor(uint8_t cls, uint8_t id, uint32_t ms, uint8_t* out = nullptr, uint16_t outMax = 0) {
    uint32_t t = millis();
    while (millis() - t < ms) {
      while (s_->available()) {
        if (!p_.feed((uint8_t)s_->read())) continue;
        if (p_.cls() == kClsNav && p_.id() == kIdPvt) { Pvt v; if (parsePvt(p_.payload(), p_.len(), v)) { pvt_ = v; pvtNew_ = true; pvtN_++; } }
        if (p_.cls() == cls && p_.id() == id) {
          if (out) memcpy(out, p_.payload(), p_.len() < outMax ? p_.len() : outMax);
          return p_.len();
        }
      }
      delay(1);
    }
    return -1;
  }

  // Send a CFG message and wait for ACK-ACK (true) / ACK-NAK or timeout (false).
  bool cfg(uint8_t id, const uint8_t* pl, uint16_t n, uint32_t ms = 1000) {
    for (int attempt = 0; attempt < 2; attempt++) {
      send(kClsCfg, id, pl, n);
      uint32_t t = millis();
      while (millis() - t < ms) {
        while (s_->available()) {
          if (!p_.feed((uint8_t)s_->read())) continue;
          if (p_.cls() == kClsNav && p_.id() == kIdPvt) { Pvt v; if (parsePvt(p_.payload(), p_.len(), v)) { pvt_ = v; pvtNew_ = true; pvtN_++; } }
          if (p_.cls() == kClsAck && p_.len() >= 2 && p_.payload()[0] == kClsCfg && p_.payload()[1] == id)
            return p_.id() == kIdAck;
        }
        delay(1);
      }
    }
    return false;
  }

  // Non-blocking: drain the stream; true if a new NAV-PVT arrived.
  bool poll() {
    while (s_->available()) {
      if (p_.feed((uint8_t)s_->read()) && p_.cls() == kClsNav && p_.id() == kIdPvt) {
        Pvt v; if (parsePvt(p_.payload(), p_.len(), v)) { pvt_ = v; pvtNew_ = true; pvtN_++; }
      }
    }
    bool n = pvtNew_; pvtNew_ = false; return n;
  }

  // MON-VER: software version string (first 30 chars) into out[31]. False if no reply.
  bool version(char out[31]) {
    uint8_t b[40];
    send(kClsMon, kIdVer, nullptr, 0);
    int n = waitFor(kClsMon, kIdVer, 1500, b, sizeof b);
    if (n < 30) return false;
    memcpy(out, b, 30); out[30] = 0; return true;
  }

  // Poll CFG-NAV5 and return the current dynamic model (0xFF if no reply).
  uint8_t dynModel() {
    uint8_t b[36];
    send(kClsCfg, kIdNav5, nullptr, 0);
    return waitFor(kClsCfg, kIdNav5, 1500, b, sizeof b) >= 36 ? b[2] : 0xFF;
  }

  const Pvt& pvt() const { return pvt_; }
  uint32_t pvtCount() const { return pvtN_; }
  const Parser& parser() const { return p_; }

 private:
  Stream* s_ = nullptr;
  Parser p_;
  Pvt pvt_;
  bool pvtNew_ = false;
  uint32_t pvtN_ = 0;
};

// Standard tracker setup for an M8 on UART1: UBX-only output, NAV-PVT every fix, dyn model, nav rate.
// Returns a bitmask of what failed (0 = all ACKed): 1 prt, 2 msg, 4 nav5, 8 rate.
inline uint8_t setupTracker(Port& p, uint8_t dynModel, uint8_t rateHz, bool nmeaToo = false) {
  uint8_t b[36], fail = 0;
  if (!p.cfg(kIdPrt, b, cfgPrtUart1(9600, true, nmeaToo, b))) fail |= 1;
  delay(50);
  if (!p.cfg(kIdMsg, b, cfgMsgRate(kClsNav, kIdPvt, 1, b))) fail |= 2;
  if (!p.cfg(kIdNav5, b, cfgNav5DynModel(dynModel, b))) fail |= 4;
  if (!p.cfg(kIdRate, b, cfgRate(rateHz >= 2 ? 500 : 1000, b))) fail |= 8;
  return fail;
}

}  // namespace ubx
#endif
