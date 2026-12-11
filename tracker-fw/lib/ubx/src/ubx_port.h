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
        onFrame();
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
          onFrame();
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
      if (p_.feed((uint8_t)s_->read())) onFrame();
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

  // Diagnostics without blocking the flight loop: requestDiag() asks for NAV-SAT + MON-HW, and poll()
  // caches the replies when they arrive (~0.5 s later at 9600 baud). satAgeMs()/hwAgeMs() say how fresh.
  void requestDiag() { send(kClsNav, kIdSat, nullptr, 0); send(kClsMon, kIdHw, nullptr, 0); }
  const uint8_t* sat(uint16_t& len) const { len = satLen_; return sat_; }
  const uint8_t* hw(uint16_t& len) const { len = hwLen_; return hw_; }
  uint32_t satAgeMs() const { return satLen_ ? millis() - satAt_ : 0xFFFFFFFF; }
  uint32_t hwAgeMs() const { return hwLen_ ? millis() - hwAt_ : 0xFFFFFFFF; }

  // Write a frame without waiting for it to leave: the UART DMAs it while the loop runs on (a 170 B frame
  // takes ~180 ms at 9600 baud). A following send() waits for this one to finish.
  void sendNoWait(const uint8_t* f, size_t n) { s_->write(f, n); }

  // MGA-DBD database dump: frames arriving while a capture buffer is set are stored whole (sync..checksum).
  // The receiver ends the dump with an MGA-ACK for msgId MGA-DBD whose first 4 payload bytes = frame count.
  void dbdCapture(uint8_t* buf, uint32_t cap) { dbdLen_ = 0; dbdN_ = 0; dbdLost_ = 0; dbdEnd_ = false; dbdEndN_ = 0; dbdCap_ = cap; dbdBuf_ = buf; }
  void dbdStop() { dbdBuf_ = nullptr; }
  bool dbdCapturing() const { return dbdBuf_ != nullptr; }
  bool dbdEnded() const { return dbdEnd_; }
  uint32_t dbdLen() const { return dbdLen_; }
  uint32_t dbdFrames() const { return dbdN_; }
  uint32_t dbdLost() const { return dbdLost_; }      // frames that did not fit
  uint32_t dbdEndCount() const { return dbdEndN_; }  // count the receiver says it sent
  uint32_t dbdLastMs() const { return dbdLastAt_; }    // millis() of the last captured frame
  // MGA-ACK-DATA0 (flow control for assistance input, enabled with cfgNavx5AckAiding).
  uint32_t mgaAcks() const { return mgaAck_; }       // every MGA-ACK seen outside a dump
  uint32_t mgaAccepted() const { return mgaOk_; }
  uint8_t mgaLastInfo() const { return mgaInfo_; }

  const Pvt& pvt() const { return pvt_; }
  uint32_t pvtCount() const { return pvtN_; }
  const Parser& parser() const { return p_; }

 private:
  void onFrame() {
    if (p_.cls() == kClsNav && p_.id() == kIdPvt) { Pvt v; if (parsePvt(p_.payload(), p_.len(), v)) { pvt_ = v; pvtNew_ = true; pvtN_++; } }
    else if (p_.cls() == kClsNav && p_.id() == kIdSat) { satLen_ = p_.len(); memcpy(sat_, p_.payload(), satLen_); satAt_ = millis(); }
    else if (p_.cls() == kClsMon && p_.id() == kIdHw && p_.len() <= sizeof hw_) { hwLen_ = p_.len(); memcpy(hw_, p_.payload(), hwLen_); hwAt_ = millis(); }
    else if (p_.cls() == kClsMga && p_.id() == kIdMgaDbd && dbdBuf_) {
      if (dbdLen_ + p_.len() + 8u <= dbdCap_) { dbdLen_ += frame(kClsMga, kIdMgaDbd, p_.payload(), p_.len(), dbdBuf_ + dbdLen_); dbdN_++; dbdLastAt_ = millis(); }
      else dbdLost_++;
    } else if (p_.cls() == kClsMga && p_.id() == kIdMgaAck && p_.len() >= 8) {
      const uint8_t* a = p_.payload();
      if (dbdBuf_ && a[3] == kIdMgaDbd) {
        dbdEnd_ = true; dbdEndN_ = (uint32_t)a[4] | (uint32_t)a[5] << 8 | (uint32_t)a[6] << 16 | (uint32_t)a[7] << 24;
      } else { mgaAck_++; if (a[0] == 1) mgaOk_++; else mgaInfo_ = a[2]; }
    }
  }
  Stream* s_ = nullptr;
  Parser p_;
  uint8_t sat_[kMaxPayload], hw_[68];
  uint16_t satLen_ = 0, hwLen_ = 0;
  uint32_t satAt_ = 0, hwAt_ = 0;
  Pvt pvt_;
  uint8_t* dbdBuf_ = nullptr;
  uint32_t dbdCap_ = 0, dbdLen_ = 0, dbdN_ = 0, dbdLost_ = 0, dbdEndN_ = 0, dbdLastAt_ = 0;
  bool dbdEnd_ = false;
  uint32_t mgaAck_ = 0, mgaOk_ = 0;
  uint8_t mgaInfo_ = 0;
  bool pvtNew_ = false;
  uint32_t pvtN_ = 0;
};

// Standard tracker setup for an M8 on UART1: UBX-only output, NAV-PVT every fix, dyn model, nav rate.
// Returns a bitmask of what failed (0 = all ACKed): 1 prt, 2 msg, 4 nav5, 8 rate, 16 sbas.
inline uint8_t setupTracker(Port& p, uint8_t dynModel, uint8_t rateHz, bool nmeaToo = false) {
  uint8_t b[36], fail = 0;
  if (!p.cfg(kIdPrt, b, cfgPrtUart1(9600, true, nmeaToo, b))) fail |= 1;
  delay(50);
  if (!p.cfg(kIdMsg, b, cfgMsgRate(kClsNav, kIdPvt, 1, b))) fail |= 2;
  if (!p.cfg(kIdNav5, b, cfgNav5DynModel(dynModel, b))) fail |= 4;
  if (!p.cfg(kIdRate, b, cfgRate(rateHz >= 2 ? 500 : 1000, b))) fail |= 8;
  if (!p.cfg(kIdSbas, b, cfgSbasAutoScan(b))) fail |= 16;
  return fail;
}

}  // namespace ubx
#endif
