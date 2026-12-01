#include <unity.h>
#include <string.h>
#include "ubx.h"

void setUp() {}
void tearDown() {}

static void test_frame_checksum_mon_ver_poll() {
  uint8_t out[8];
  size_t n = ubx::frame(0x0A, 0x04, nullptr, 0, out);
  const uint8_t expect[] = {0xB5, 0x62, 0x0A, 0x04, 0x00, 0x00, 0x0E, 0x34};   // standard MON-VER poll
  TEST_ASSERT_EQUAL(8, n);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expect, out, 8);
}

static void test_parser_roundtrip_and_bad_checksum() {
  uint8_t pl[5] = {1, 2, 3, 4, 5}, f[16];
  size_t n = ubx::frame(0x01, 0x07, pl, 5, f);
  ubx::Parser p; int done = 0;
  for (size_t i = 0; i < n; i++) done += p.feed(f[i]);
  TEST_ASSERT_EQUAL(1, done);
  TEST_ASSERT_EQUAL(0x01, p.cls()); TEST_ASSERT_EQUAL(0x07, p.id()); TEST_ASSERT_EQUAL(5, p.len());
  TEST_ASSERT_EQUAL_UINT8_ARRAY(pl, p.payload(), 5);
  f[n - 1] ^= 0xFF;                                     // corrupt
  done = 0; for (size_t i = 0; i < n; i++) done += p.feed(f[i]);
  TEST_ASSERT_EQUAL(0, done); TEST_ASSERT_EQUAL(1, p.badChecksums());
}

static void test_parser_skips_nmea_noise() {
  const char* nmea = "$GNGGA,,,,,,0,00,99.99,,,,,,*56\r\n";
  uint8_t f[8]; size_t n = ubx::frame(0x05, 0x01, nullptr, 0, f);
  ubx::Parser p; int done = 0;
  for (const char* c = nmea; *c; c++) done += p.feed((uint8_t)*c);
  for (size_t i = 0; i < n; i++) done += p.feed(f[i]);
  TEST_ASSERT_EQUAL(1, done); TEST_ASSERT_EQUAL(0x05, p.cls());
}

static void test_parse_pvt() {
  uint8_t pl[92] = {0};
  auto p32 = [&](int o, int32_t v) { memcpy(pl + o, &v, 4); };
  p32(0, 123456000); pl[4] = 0xEA; pl[5] = 0x07; pl[6] = 11; pl[7] = 30; pl[8] = 21; pl[9] = 54; pl[10] = 32; pl[11] = 0x07;
  pl[20] = 3; pl[21] = 1; pl[23] = 9;
  p32(24, -893519000); p32(28, 430882000); p32(36, 262500); p32(40, 2500);
  p32(48, 1500); p32(52, -250); p32(56, -12000);
  ubx::Pvt v;
  TEST_ASSERT_TRUE(ubx::parsePvt(pl, 92, v));
  TEST_ASSERT_EQUAL(3, v.fixType); TEST_ASSERT_TRUE(v.gnssFixOk); TEST_ASSERT_EQUAL(9, v.numSv);
  TEST_ASSERT_DOUBLE_WITHIN(1e-7, 43.0882, v.latDeg); TEST_ASSERT_DOUBLE_WITHIN(1e-7, -89.3519, v.lonDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 262.5f, v.altMslM); TEST_ASSERT_FLOAT_WITHIN(1e-3, 2.5f, v.hAccM);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, -12.0f, v.velD);
  TEST_ASSERT_EQUAL_UINT32(1796075672u, ubx::unixTime(v));   // 2026-11-30T21:54:32Z
  TEST_ASSERT_FALSE(ubx::parsePvt(pl, 84, v));
}

static void test_cfg_builders() {
  uint8_t b[36];
  TEST_ASSERT_EQUAL(36, ubx::cfgNav5DynModel(8, b)); TEST_ASSERT_EQUAL(0x01, b[0]); TEST_ASSERT_EQUAL(8, b[2]);
  TEST_ASSERT_EQUAL(20, ubx::cfgPrtUart1(9600, true, false, b));
  TEST_ASSERT_EQUAL(1, b[0]); TEST_ASSERT_EQUAL(0x80, b[8]); TEST_ASSERT_EQUAL(0x25, b[9]); TEST_ASSERT_EQUAL(0x03, b[12]); TEST_ASSERT_EQUAL(0x01, b[14]);
  TEST_ASSERT_EQUAL(6, ubx::cfgRate(500, b)); TEST_ASSERT_EQUAL(0xF4, b[0]); TEST_ASSERT_EQUAL(0x01, b[1]);
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_frame_checksum_mon_ver_poll);
  RUN_TEST(test_parser_roundtrip_and_bad_checksum);
  RUN_TEST(test_parser_skips_nmea_noise);
  RUN_TEST(test_parse_pvt);
  RUN_TEST(test_cfg_builders);
  return UNITY_END();
}
