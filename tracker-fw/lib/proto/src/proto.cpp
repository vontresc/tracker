#include "proto.h"
#include <math.h>
#include <string.h>

namespace proto {

// ---------------- minimal SHA-256 / HMAC (portable, host + MCU) ----------------
namespace {
struct Sha256 {
  uint32_t h[8]; uint64_t len = 0; uint8_t buf[64]; size_t bl = 0;
  static uint32_t rotr(uint32_t x, int n) { return (x >> n) | (x << (32 - n)); }
  Sha256() {
    static const uint32_t iv[8] = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
                                   0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    memcpy(h, iv, sizeof h);
  }
  void block(const uint8_t* p) {
    static const uint32_t k[64] = {
      0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
      0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
      0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
      0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
      0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
      0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
      0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
      0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
    uint32_t w[64];
    for (int i = 0; i < 16; i++) w[i] = (uint32_t)p[4*i] << 24 | (uint32_t)p[4*i+1] << 16 | (uint32_t)p[4*i+2] << 8 | p[4*i+3];
    for (int i = 16; i < 64; i++) {
      uint32_t s0 = rotr(w[i-15],7) ^ rotr(w[i-15],18) ^ (w[i-15] >> 3);
      uint32_t s1 = rotr(w[i-2],17) ^ rotr(w[i-2],19) ^ (w[i-2] >> 10);
      w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a=h[0],b=h[1],c=h[2],d=h[3],e=h[4],f=h[5],g=h[6],hh=h[7];
    for (int i = 0; i < 64; i++) {
      uint32_t S1 = rotr(e,6) ^ rotr(e,11) ^ rotr(e,25);
      uint32_t ch = (e & f) ^ (~e & g);
      uint32_t t1 = hh + S1 + ch + k[i] + w[i];
      uint32_t S0 = rotr(a,2) ^ rotr(a,13) ^ rotr(a,22);
      uint32_t mj = (a & b) ^ (a & c) ^ (b & c);
      uint32_t t2 = S0 + mj;
      hh=g; g=f; f=e; e=d+t1; d=c; c=b; b=a; a=t1+t2;
    }
    h[0]+=a; h[1]+=b; h[2]+=c; h[3]+=d; h[4]+=e; h[5]+=f; h[6]+=g; h[7]+=hh;
  }
  void update(const uint8_t* p, size_t n) {
    len += n;
    while (n) {
      size_t take = 64 - bl; if (take > n) take = n;
      memcpy(buf + bl, p, take); bl += take; p += take; n -= take;
      if (bl == 64) { block(buf); bl = 0; }
    }
  }
  void final(uint8_t out[32]) {
    uint64_t bits = len * 8;
    uint8_t pad = 0x80; update(&pad, 1);
    uint8_t z = 0; while (bl != 56) update(&z, 1);
    uint8_t L[8]; for (int i = 0; i < 8; i++) L[i] = (uint8_t)(bits >> (56 - 8*i));
    update(L, 8);
    for (int i = 0; i < 8; i++) { out[4*i]=h[i]>>24; out[4*i+1]=h[i]>>16; out[4*i+2]=h[i]>>8; out[4*i+3]=h[i]; }
  }
};

void hmacSha256(const uint8_t* key, size_t keyLen, const uint8_t* data, size_t len, uint8_t out[32]) {
  uint8_t k[64] = {0};
  if (keyLen > 64) { Sha256 s; s.update(key, keyLen); s.final(k); } else memcpy(k, key, keyLen);
  uint8_t ipad[64], opad[64];
  for (int i = 0; i < 64; i++) { ipad[i] = k[i] ^ 0x36; opad[i] = k[i] ^ 0x5c; }
  uint8_t inner[32];
  { Sha256 s; s.update(ipad, 64); s.update(data, len); s.final(inner); }
  { Sha256 s; s.update(opad, 64); s.update(inner, 32); s.final(out); }
}

// little-endian packers
void put16(uint8_t* p, uint16_t v) { p[0]=v; p[1]=v>>8; }
void put24(uint8_t* p, uint32_t v) { p[0]=v; p[1]=v>>8; p[2]=v>>16; }
void put32(uint8_t* p, uint32_t v) { p[0]=v; p[1]=v>>8; p[2]=v>>16; p[3]=v>>24; }
uint16_t get16(const uint8_t* p) { return p[0] | (uint16_t)p[1] << 8; }
uint32_t get24(const uint8_t* p) { return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16; }
uint32_t get32(const uint8_t* p) { return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
int32_t  sext24(uint32_t v) { return (v & 0x800000) ? (int32_t)(v | 0xFF000000u) : (int32_t)v; }

template <typename T> T clampT(double v, double lo, double hi) {
  if (v < lo) v = lo; if (v > hi) v = hi; return (T)lround(v);
}
}  // namespace

void computeTag(const uint8_t key[kKeyLen], const uint8_t* data, size_t len, uint8_t out[kTagLen]) {
  uint8_t full[32];
  hmacSha256(key, kKeyLen, data, len, full);
  memcpy(out, full, kTagLen);
}

const char* toString(DecodeResult r) {
  switch (r) {
    case DecodeResult::Ok: return "ok";
    case DecodeResult::TooShort: return "too_short";
    case DecodeResult::BadVersion: return "bad_version";
    case DecodeResult::BadType: return "bad_type";
    case DecodeResult::BadTag: return "bad_tag";
    case DecodeResult::Replay: return "replay";
  }
  return "?";
}

size_t encodeTelemetry(const Telemetry& t, const uint8_t key[kKeyLen], uint8_t o[kTelemetryLen]) {
  memset(o, 0, kTelemetryLen);
  o[0] = (kVersion << 4) | ((t.slot & 3) << 2) | (uint8_t)PktType::Telemetry;
  put16(o + 1, t.trackerId);
  put16(o + 3, t.seq);
  uint8_t f = 0;
  if (t.fix3d) f |= kFlagFix3D;
  if (t.velValid) f |= kFlagVelValid;
  if (t.baroValid) f |= kFlagBaroValid;
  if (t.attValid) f |= kFlagAttValid;
  if (t.timeValid) f |= kFlagTimeValid;
  f |= ((uint8_t)t.state & 0x07) << 5;
  o[5] = f;
  put32(o + 6, t.itowMs);
  put32(o + 10, (uint32_t)clampT<int32_t>(t.latDeg * 1e7, -900000000.0, 900000000.0));
  put32(o + 14, (uint32_t)clampT<int32_t>(t.lonDeg * 1e7, -1800000000.0, 1800000000.0));
  put24(o + 18, (uint32_t)clampT<int32_t>(t.altMslM * 10.0, -8388608.0, 8388607.0) & 0xFFFFFF);
  put16(o + 21, (uint16_t)clampT<int16_t>(t.velN * 10.0, -32768, 32767));
  put16(o + 23, (uint16_t)clampT<int16_t>(t.velE * 10.0, -32768, 32767));
  put16(o + 25, (uint16_t)clampT<int16_t>(t.velD * 10.0, -32768, 32767));
  o[27] = t.sats;
  o[28] = clampT<uint8_t>(t.hAccM, 0, 255);
  put24(o + 29, clampT<uint32_t>(t.pressurePa, 0, 16777215.0));
  o[32] = (uint8_t)clampT<int8_t>(t.tempC, -128, 127);
  put16(o + 33, (uint16_t)clampT<int16_t>(t.rollDeg * 100.0, -18000, 18000));
  put16(o + 35, (uint16_t)clampT<int16_t>(t.pitchDeg * 100.0, -9000, 9000));
  double hd = fmod(t.headingDeg, 360.0); if (hd < 0) hd += 360.0;
  put16(o + 37, clampT<uint16_t>(hd * 100.0, 0, 35999));
  o[39] = clampT<uint8_t>((t.battV * 1000.0 - 2500.0) / 10.0, 0, 255);
  computeTag(key, o, kBodyLen, o + kBodyLen);
  return kTelemetryLen;
}

bool peekHeader(const uint8_t* b, size_t len, uint8_t& version, PktType& type, uint16_t& id) {
  if (len < 3) return false;
  version = b[0] >> 4; type = (PktType)(b[0] & 0x03); id = get16(b + 1);
  return true;
}

DecodeResult decodeTelemetry(const uint8_t* b, size_t len, const uint8_t key[kKeyLen], Telemetry& t) {
  if (len < kTelemetryLen) return DecodeResult::TooShort;
  if ((b[0] >> 4) != kVersion) return DecodeResult::BadVersion;
  if ((b[0] & 0x03) != (uint8_t)PktType::Telemetry) return DecodeResult::BadType;
  uint8_t tag[kTagLen];
  computeTag(key, b, kBodyLen, tag);
  uint8_t diff = 0; for (size_t i = 0; i < kTagLen; i++) diff |= tag[i] ^ b[kBodyLen + i];
  if (diff) return DecodeResult::BadTag;

  t.trackerId = get16(b + 1);
  t.slot = (b[0] >> 2) & 3;
  t.seq = get16(b + 3);
  uint8_t f = b[5];
  t.fix3d = f & kFlagFix3D; t.velValid = f & kFlagVelValid; t.baroValid = f & kFlagBaroValid;
  t.attValid = f & kFlagAttValid; t.timeValid = f & kFlagTimeValid;
  t.state = (FlightState)((f >> 5) & 0x07);
  t.itowMs = get32(b + 6);
  t.latDeg = (int32_t)get32(b + 10) / 1e7;
  t.lonDeg = (int32_t)get32(b + 14) / 1e7;
  t.altMslM = sext24(get24(b + 18)) / 10.0f;
  t.velN = (int16_t)get16(b + 21) / 10.0f;
  t.velE = (int16_t)get16(b + 23) / 10.0f;
  t.velD = (int16_t)get16(b + 25) / 10.0f;
  t.sats = b[27];
  t.hAccM = b[28];
  t.pressurePa = (float)get24(b + 29);
  t.tempC = (int8_t)b[32];
  t.rollDeg = (int16_t)get16(b + 33) / 100.0f;
  t.pitchDeg = (int16_t)get16(b + 35) / 100.0f;
  t.headingDeg = get16(b + 37) / 100.0f;
  t.battV = (b[39] * 10.0f + 2500.0f) / 1000.0f;
  return DecodeResult::Ok;
}

const char* toString(Cmd c) {
  switch (c) { case Cmd::WifiOn: return "wifi"; case Cmd::Rearm: return "rearm"; case Cmd::PowerOff: return "poweroff"; }
  return "?";
}
bool parseCmd(const char* s, Cmd& out) {
  if (!s) return false;
  if (!strcmp(s, "wifi")) { out = Cmd::WifiOn; return true; }
  if (!strcmp(s, "rearm")) { out = Cmd::Rearm; return true; }
  if (!strcmp(s, "poweroff")) { out = Cmd::PowerOff; return true; }
  return false;
}

static bool tagOk(const uint8_t key[kKeyLen], const uint8_t* b, size_t bodyLen) {
  uint8_t tag[kTagLen]; computeTag(key, b, bodyLen, tag);
  uint8_t d = 0; for (size_t i = 0; i < kTagLen; i++) d |= tag[i] ^ b[bodyLen + i];
  return d == 0;
}

size_t encodeCommand(const Command& c, const uint8_t key[kKeyLen], uint8_t o[kCmdLen]) {
  memset(o, 0, kCmdLen);
  o[0] = (kVersion << 4) | (uint8_t)PktType::Command;
  put16(o + 1, c.targetId); put16(o + 3, c.seq); o[5] = (uint8_t)c.cmd; put32(o + 6, c.arg);
  computeTag(key, o, kCmdBodyLen, o + kCmdBodyLen);
  return kCmdLen;
}
DecodeResult decodeCommand(const uint8_t* b, size_t len, const uint8_t key[kKeyLen], Command& c) {
  if (len < kCmdLen) return DecodeResult::TooShort;
  if ((b[0] >> 4) != kVersion) return DecodeResult::BadVersion;
  if ((b[0] & 0x03) != (uint8_t)PktType::Command) return DecodeResult::BadType;
  if (!tagOk(key, b, kCmdBodyLen)) return DecodeResult::BadTag;
  c.targetId = get16(b + 1); c.seq = get16(b + 3); c.cmd = (Cmd)b[5]; c.arg = get32(b + 6);
  return DecodeResult::Ok;
}
size_t encodeAck(const Ack& a, const uint8_t key[kKeyLen], uint8_t o[kAckLen]) {
  memset(o, 0, kAckLen);
  o[0] = (kVersion << 4) | ((a.slot & 3) << 2) | (uint8_t)PktType::Ack;
  put16(o + 1, a.trackerId); put16(o + 3, a.cmdSeq); o[5] = a.result;
  computeTag(key, o, kCmdBodyLen, o + kCmdBodyLen);
  return kAckLen;
}
DecodeResult decodeAck(const uint8_t* b, size_t len, const uint8_t key[kKeyLen], Ack& a) {
  if (len < kAckLen) return DecodeResult::TooShort;
  if ((b[0] >> 4) != kVersion) return DecodeResult::BadVersion;
  if ((b[0] & 0x03) != (uint8_t)PktType::Ack) return DecodeResult::BadType;
  if (!tagOk(key, b, kCmdBodyLen)) return DecodeResult::BadTag;
  a.trackerId = get16(b + 1); a.slot = (b[0] >> 2) & 3; a.cmdSeq = get16(b + 3); a.result = b[5];
  return DecodeResult::Ok;
}

bool ReplayGuard::accept(uint16_t seq) {
  if (!have_) { have_ = true; last_ = seq; gap_ = 0; return true; }
  uint16_t d = (uint16_t)(seq - last_);
  if (d == 0 || d >= 0x8000) return false;   // duplicate or older
  gap_ = d - 1; last_ = seq; return true;
}

bool ReplayGuard::acceptOrResync(uint16_t seq, bool stale) {
  resynced_ = false;
  if (accept(seq)) { run_ = 0; return true; }
  if (!stale) { run_ = 0; return false; }
  if (run_ && (uint16_t)(seq - runSeq_) >= 1 && (uint16_t)(seq - runSeq_) < 16) run_++;
  else run_ = 1;
  runSeq_ = seq;
  if (run_ < kResyncRun) return false;
  run_ = 0; last_ = seq; gap_ = 0; have_ = true; resynced_ = true;
  return true;
}

float derivedGroundSpeed(const Telemetry& t) { return sqrtf(t.velN * t.velN + t.velE * t.velE); }
float derivedCourseDeg(const Telemetry& t) {
  float c = atan2f(t.velE, t.velN) * 180.0f / (float)M_PI; return c < 0 ? c + 360.0f : c;
}
float derivedClimb(const Telemetry& t) { return -t.velD; }

}  // namespace proto
