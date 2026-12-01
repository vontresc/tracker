// Rocket tracker LoRa protocol v1 — see tracker-software-plan.md §4.2
// Pure C++ (no Arduino), host-testable.
#pragma once
#include <stddef.h>
#include <stdint.h>

namespace proto {

constexpr uint8_t  kVersion        = 1;
constexpr size_t   kBodyLen        = 40;
constexpr size_t   kTagLen         = 4;
constexpr size_t   kTelemetryLen   = kBodyLen + kTagLen;   // 44
constexpr size_t   kKeyLen         = 16;
constexpr size_t   kCmdBodyLen     = 12;
constexpr size_t   kCmdLen         = kCmdBodyLen + kTagLen; // 16

enum class PktType : uint8_t { Telemetry = 0, Status = 1, Command = 2, Ack = 3 };

enum Flags : uint8_t {
  kFlagFix3D     = 1 << 0,
  kFlagVelValid  = 1 << 1,
  kFlagBaroValid = 1 << 2,
  kFlagAttValid  = 1 << 3,
  kFlagTimeValid = 1 << 4,
  // bits 5..7 = flight state
};

enum class FlightState : uint8_t { Pad = 0, Boost = 1, Coast = 2, Descent = 3, Landed = 4, Unknown = 7 };

// Engineering-unit telemetry (what the app works with).
struct Telemetry {
  uint16_t trackerId = 0;
  uint8_t  slot = 0;          // TDMA slot 0..3 (carried in header bits 2-3 so the base can time uplinks)
  uint16_t seq = 0;
  bool     fix3d = false, velValid = false, baroValid = false, attValid = false, timeValid = false;
  FlightState state = FlightState::Unknown;
  uint32_t itowMs = 0;        // GPS time of week, ms
  double   latDeg = 0, lonDeg = 0;
  float    altMslM = 0;
  float    velN = 0, velE = 0, velD = 0;   // m/s, NED
  uint8_t  sats = 0;
  float    hAccM = 0;
  float    pressurePa = 0;
  float    tempC = 0;
  // Attitude is in the ROCKET frame (Phase 5b): pitchDeg = nose elevation above the horizon (+90 = straight up),
  // headingDeg = compass direction the nose leans toward, rollDeg = spin about the long axis (board face azimuth).
  float    rollDeg = 0, pitchDeg = 0, headingDeg = 0;
  float    battV = 0;
};

enum class DecodeResult : uint8_t {
  Ok = 0, TooShort, BadVersion, BadType, BadTag, Replay
};
const char* toString(DecodeResult r);

// HMAC-SHA256(key, data) truncated to 4 bytes. Implemented in proto.cpp (portable SHA-256).
void computeTag(const uint8_t key[kKeyLen], const uint8_t* data, size_t len, uint8_t out[kTagLen]);

// Encode/decode telemetry. Encode always writes kTelemetryLen bytes.
size_t encodeTelemetry(const Telemetry& t, const uint8_t key[kKeyLen], uint8_t out[kTelemetryLen]);
DecodeResult decodeTelemetry(const uint8_t* buf, size_t len, const uint8_t key[kKeyLen], Telemetry& out);

// ---------------- uplink (Phase 6) ----------------
// Header byte 0: version<<4 | slot<<2 | type   (type in bits 0-1)
// PowerOff: the tracker refuses it in flight (BOOST/COAST/DESCENT) and ACKs with result 2.
enum class Cmd : uint8_t { WifiOn = 1, Rearm = 2, PowerOff = 3 };
const char* toString(Cmd c);
bool parseCmd(const char* s, Cmd& out);

struct Command {             // base -> tracker, 16 bytes on air
  uint16_t targetId = 0;     // 0xFFFF = all trackers
  uint16_t seq = 0;
  Cmd      cmd = Cmd::WifiOn;
  uint32_t arg = 0;
};
struct Ack {                 // tracker -> base, 16 bytes on air (sent in the tracker's own slot)
  uint16_t trackerId = 0;
  uint8_t  slot = 0;
  uint16_t cmdSeq = 0;
  uint8_t  result = 0;       // 0 = ok
};
constexpr size_t kAckLen = kCmdLen;
size_t encodeCommand(const Command& c, const uint8_t key[kKeyLen], uint8_t out[kCmdLen]);
DecodeResult decodeCommand(const uint8_t* buf, size_t len, const uint8_t key[kKeyLen], Command& out);
size_t encodeAck(const Ack& a, const uint8_t key[kKeyLen], uint8_t out[kAckLen]);
DecodeResult decodeAck(const uint8_t* buf, size_t len, const uint8_t key[kKeyLen], Ack& out);

// Peek header without authenticating (for stats on foreign traffic).
bool peekHeader(const uint8_t* buf, size_t len, uint8_t& version, PktType& type, uint16_t& trackerId);

// Per-tracker replay window: accepts seq strictly newer (mod 2^16) within half the space.
class ReplayGuard {
 public:
  // Returns true if seq is acceptable and records it.
  bool accept(uint16_t seq);
  // Like accept(), but if the sender has been silent (`stale`, e.g. it rebooted and its counter restarted)
  // a backwards jump is accepted once kResyncRun consecutive, increasing seqs arrive. A replay of a
  // captured run is only possible while the real tracker is off the air, which costs little here.
  bool acceptOrResync(uint16_t seq, bool stale);
  static constexpr uint8_t kResyncRun = 3;
  bool resynced() const { return resynced_; }   // last accept was a resync (don't count the jump as loss)
  void reset() { have_ = false; run_ = 0; }
  uint16_t last() const { return last_; }
  // Number of packets missed (seq gaps) since last accept; valid after accept() returns true.
  uint16_t lastGap() const { return gap_; }
 private:
  bool have_ = false, resynced_ = false;
  uint16_t last_ = 0, gap_ = 0, runSeq_ = 0;
  uint8_t run_ = 0;
};

// Helpers
float derivedGroundSpeed(const Telemetry& t);   // m/s
float derivedCourseDeg(const Telemetry& t);     // 0..360, true
float derivedClimb(const Telemetry& t);         // m/s, +up

}  // namespace proto
