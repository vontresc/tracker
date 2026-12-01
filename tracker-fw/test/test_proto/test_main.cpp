#include <unity.h>
#include <initializer_list>
#include <math.h>
#include <string.h>
#include "proto.h"

using namespace proto;

static uint8_t KEY[kKeyLen];

void setUp() { for (int i = 0; i < (int)kKeyLen; i++) KEY[i] = (uint8_t)i; }
void tearDown() {}

static Telemetry sample() {
  Telemetry t;
  t.trackerId = 0xBEEF; t.seq = 1234;
  t.fix3d = t.velValid = t.baroValid = t.timeValid = true; t.attValid = false;
  t.state = FlightState::Coast;
  t.itowMs = 345678900;
  t.latDeg = 43.0909305; t.lonDeg = -89.3508402;
  t.altMslM = 3048.7f;
  t.velN = 12.3f; t.velE = -4.5f; t.velD = -250.1f;
  t.sats = 17; t.hAccM = 2.4f;
  t.pressurePa = 69681.0f; t.tempC = -12.0f;
  t.rollDeg = 1.23f; t.pitchDeg = 87.5f; t.headingDeg = 359.99f;
  t.battV = 3.87f;
  return t;
}

void test_known_hmac_vector() {
  // Python: hmac.new(bytes(range(16)), bytes(range(40)), sha256).digest()[:4] == daf64638
  uint8_t data[40]; for (int i = 0; i < 40; i++) data[i] = (uint8_t)i;
  uint8_t tag[4]; computeTag(KEY, data, 40, tag);
  const uint8_t expect[4] = {0xda, 0xf6, 0x46, 0x38};
  TEST_ASSERT_EQUAL_HEX8_ARRAY(expect, tag, 4);
}

void test_size_is_44() {
  uint8_t buf[kTelemetryLen];
  TEST_ASSERT_EQUAL(44, encodeTelemetry(sample(), KEY, buf));
  TEST_ASSERT_EQUAL_HEX8(0x10, buf[0]);   // v1, type 0
}

void test_round_trip() {
  Telemetry in = sample(), out;
  uint8_t buf[kTelemetryLen];
  encodeTelemetry(in, KEY, buf);
  TEST_ASSERT_EQUAL(DecodeResult::Ok, decodeTelemetry(buf, sizeof buf, KEY, out));
  TEST_ASSERT_EQUAL_HEX16(in.trackerId, out.trackerId);
  TEST_ASSERT_EQUAL(in.seq, out.seq);
  TEST_ASSERT_TRUE(out.fix3d); TEST_ASSERT_TRUE(out.velValid); TEST_ASSERT_TRUE(out.baroValid);
  TEST_ASSERT_FALSE(out.attValid); TEST_ASSERT_TRUE(out.timeValid);
  TEST_ASSERT_EQUAL((int)FlightState::Coast, (int)out.state);
  TEST_ASSERT_EQUAL_UINT32(in.itowMs, out.itowMs);
  TEST_ASSERT_DOUBLE_WITHIN(1e-7, in.latDeg, out.latDeg);
  TEST_ASSERT_DOUBLE_WITHIN(1e-7, in.lonDeg, out.lonDeg);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, in.altMslM, out.altMslM);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, in.velN, out.velN);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, in.velE, out.velE);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, in.velD, out.velD);
  TEST_ASSERT_EQUAL(17, out.sats);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, in.hAccM, out.hAccM);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, in.pressurePa, out.pressurePa);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, in.tempC, out.tempC);
  TEST_ASSERT_FLOAT_WITHIN(0.006f, in.rollDeg, out.rollDeg);
  TEST_ASSERT_FLOAT_WITHIN(0.006f, in.pitchDeg, out.pitchDeg);
  TEST_ASSERT_FLOAT_WITHIN(0.006f, in.headingDeg, out.headingDeg);
  TEST_ASSERT_FLOAT_WITHIN(0.006f, in.battV, out.battV);
}

void test_negative_altitude_and_limits() {
  Telemetry in = sample(), out; uint8_t buf[kTelemetryLen];
  in.altMslM = -420.5f;   // Dead Sea
  in.velD = 4000.0f;      // clamps to 3276.7
  in.battV = 1.0f;        // clamps to 2.5
  in.headingDeg = -10.0f; // wraps to 350
  encodeTelemetry(in, KEY, buf);
  TEST_ASSERT_EQUAL(DecodeResult::Ok, decodeTelemetry(buf, sizeof buf, KEY, out));
  TEST_ASSERT_FLOAT_WITHIN(0.05f, -420.5f, out.altMslM);
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 3276.7f, out.velD);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.5f, out.battV);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 350.0f, out.headingDeg);
}

void test_bad_tag_wrong_key_and_tamper() {
  Telemetry out; uint8_t buf[kTelemetryLen];
  encodeTelemetry(sample(), KEY, buf);
  uint8_t other[kKeyLen]; memcpy(other, KEY, kKeyLen); other[0] ^= 1;
  TEST_ASSERT_EQUAL(DecodeResult::BadTag, decodeTelemetry(buf, sizeof buf, other, out));
  buf[12] ^= 0x01;   // flip a latitude bit
  TEST_ASSERT_EQUAL(DecodeResult::BadTag, decodeTelemetry(buf, sizeof buf, KEY, out));
}

void test_truncated_version_type() {
  Telemetry out; uint8_t buf[kTelemetryLen];
  encodeTelemetry(sample(), KEY, buf);
  TEST_ASSERT_EQUAL(DecodeResult::TooShort, decodeTelemetry(buf, 43, KEY, out));
  uint8_t b2[kTelemetryLen]; memcpy(b2, buf, sizeof b2); b2[0] = 0x20;
  TEST_ASSERT_EQUAL(DecodeResult::BadVersion, decodeTelemetry(b2, sizeof b2, KEY, out));
  memcpy(b2, buf, sizeof b2); b2[0] = 0x12;
  TEST_ASSERT_EQUAL(DecodeResult::BadType, decodeTelemetry(b2, sizeof b2, KEY, out));
}

void test_slot_in_header() {
  for (uint8_t slot = 0; slot < 4; slot++) {
    Telemetry in = sample(), out; in.slot = slot; uint8_t buf[kTelemetryLen];
    encodeTelemetry(in, KEY, buf);
    TEST_ASSERT_EQUAL(DecodeResult::Ok, decodeTelemetry(buf, sizeof buf, KEY, out));
    TEST_ASSERT_EQUAL(slot, out.slot);
    uint8_t v; PktType ty; uint16_t id;
    TEST_ASSERT_TRUE(peekHeader(buf, sizeof buf, v, ty, id));
    TEST_ASSERT_EQUAL((int)PktType::Telemetry, (int)ty);
  }
}

void test_cmd_names_roundtrip() {
  for (Cmd c : {Cmd::WifiOn, Cmd::Rearm, Cmd::PowerOff}) { Cmd o; TEST_ASSERT_TRUE(parseCmd(toString(c), o)); TEST_ASSERT_EQUAL((int)c, (int)o); }
  Cmd o; TEST_ASSERT_FALSE(parseCmd("selfdestruct", o)); TEST_ASSERT_FALSE(parseCmd(nullptr, o));
  Command c; c.targetId = 0x0002; c.seq = 7; c.cmd = Cmd::PowerOff; uint8_t b[kCmdLen]; encodeCommand(c, KEY, b);
  Command d; TEST_ASSERT_EQUAL(DecodeResult::Ok, decodeCommand(b, sizeof b, KEY, d)); TEST_ASSERT_EQUAL((int)Cmd::PowerOff, (int)d.cmd);
}

void test_command_roundtrip_and_auth() {
  Command c; c.targetId = 0x0001; c.seq = 4242; c.cmd = Cmd::WifiOn; c.arg = 0xDEADBEEF;
  uint8_t b[kCmdLen]; TEST_ASSERT_EQUAL(16, encodeCommand(c, KEY, b));
  Command d; TEST_ASSERT_EQUAL(DecodeResult::Ok, decodeCommand(b, sizeof b, KEY, d));
  TEST_ASSERT_EQUAL_HEX16(0x0001, d.targetId); TEST_ASSERT_EQUAL(4242, d.seq);
  TEST_ASSERT_EQUAL((int)Cmd::WifiOn, (int)d.cmd); TEST_ASSERT_EQUAL_HEX32(0xDEADBEEF, d.arg);
  b[5] ^= 0x03;                                                   // tamper: wifi -> something else
  TEST_ASSERT_EQUAL(DecodeResult::BadTag, decodeCommand(b, sizeof b, KEY, d));
  Telemetry t; uint8_t tb[kTelemetryLen]; encodeTelemetry(sample(), KEY, tb);
  TEST_ASSERT_EQUAL(DecodeResult::BadType, decodeCommand(tb, sizeof tb, KEY, d));   // telemetry isn't a command
  encodeCommand(c, KEY, b);
  TEST_ASSERT_EQUAL(DecodeResult::TooShort, decodeTelemetry(b, sizeof b, KEY, t));   // 16-byte command can't parse as telemetry
}

void test_ack_roundtrip() {
  Ack a; a.trackerId = 0x0007; a.slot = 2; a.cmdSeq = 99; a.result = 0;
  uint8_t b[kAckLen]; encodeAck(a, KEY, b);
  Ack d; TEST_ASSERT_EQUAL(DecodeResult::Ok, decodeAck(b, sizeof b, KEY, d));
  TEST_ASSERT_EQUAL_HEX16(0x0007, d.trackerId); TEST_ASSERT_EQUAL(2, d.slot); TEST_ASSERT_EQUAL(99, d.cmdSeq);
  uint8_t other[kKeyLen]; memcpy(other, KEY, kKeyLen); other[3] ^= 0x80;
  TEST_ASSERT_EQUAL(DecodeResult::BadTag, decodeAck(b, sizeof b, other, d));
  Command c; TEST_ASSERT_EQUAL(DecodeResult::BadType, decodeCommand(b, sizeof b, KEY, c));
  Cmd x; TEST_ASSERT_TRUE(parseCmd("wifi", x)); TEST_ASSERT_EQUAL_STRING("wifi", toString(x)); TEST_ASSERT_FALSE(parseCmd("selfdestruct", x));
}

void test_replay_resync() {
  proto::ReplayGuard g;
  TEST_ASSERT_TRUE(g.accept(5050));
  TEST_ASSERT_FALSE(g.acceptOrResync(1, false));   // not stale: plain replay rejection
  TEST_ASSERT_FALSE(g.acceptOrResync(2, false));
  TEST_ASSERT_FALSE(g.acceptOrResync(3, false));
  TEST_ASSERT_FALSE(g.acceptOrResync(10, true));    // stale: needs a run of 3 increasing seqs
  TEST_ASSERT_FALSE(g.acceptOrResync(11, true));
  TEST_ASSERT_TRUE(g.acceptOrResync(12, true));
  TEST_ASSERT_TRUE(g.resynced());
  TEST_ASSERT_TRUE(g.acceptOrResync(13, false));
  TEST_ASSERT_FALSE(g.resynced());
  TEST_ASSERT_FALSE(g.acceptOrResync(13, false));   // duplicate still rejected
  TEST_ASSERT_FALSE(g.acceptOrResync(5, true));     // a single stale old packet doesn't resync
}

void test_replay_guard() {
  ReplayGuard g;
  TEST_ASSERT_TRUE(g.accept(100));
  TEST_ASSERT_FALSE(g.accept(100));          // duplicate
  TEST_ASSERT_FALSE(g.accept(99));           // older
  TEST_ASSERT_TRUE(g.accept(103));           // gap of 2
  TEST_ASSERT_EQUAL(2, g.lastGap());
  ReplayGuard w; w.accept(65534);
  TEST_ASSERT_TRUE(w.accept(1));             // wraps
  TEST_ASSERT_EQUAL(2, w.lastGap());
}

void test_derived() {
  Telemetry t; t.velN = 3; t.velE = 4; t.velD = -2;
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 5.0f, derivedGroundSpeed(t));
  TEST_ASSERT_FLOAT_WITHIN(1e-2, 53.13f, derivedCourseDeg(t));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 2.0f, derivedClimb(t));
  t.velN = 0; t.velE = -1;
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 270.0f, derivedCourseDeg(t));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_known_hmac_vector);
  RUN_TEST(test_size_is_44);
  RUN_TEST(test_round_trip);
  RUN_TEST(test_negative_altitude_and_limits);
  RUN_TEST(test_bad_tag_wrong_key_and_tamper);
  RUN_TEST(test_truncated_version_type);
  RUN_TEST(test_slot_in_header);
  RUN_TEST(test_cmd_names_roundtrip);
  RUN_TEST(test_command_roundtrip_and_auth);
  RUN_TEST(test_ack_roundtrip);
  RUN_TEST(test_replay_guard);
  RUN_TEST(test_replay_resync);
  RUN_TEST(test_derived);
  return UNITY_END();
}
