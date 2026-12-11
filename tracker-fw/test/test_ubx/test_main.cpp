#include <unity.h>
#include <string.h>
#include "ubx.h"
#include "dbd.h"

void setUp() {}
void tearDown() {}

static void test_dbd_image_roundtrip() {
  static uint8_t img[1024];
  memset(img, 0xFF, sizeof img);
  uint8_t pl[30]; for (int i = 0; i < 30; i++) pl[i] = (uint8_t)i;
  uint32_t off = sizeof(ubx::dbd::Header);
  off += ubx::frame(0x13, 0x80, pl, 30, img + off);
  off += ubx::frame(0x13, 0x80, pl, 12, img + off);
  ubx::dbd::Header h{}; h.seq = 7; h.len = off - sizeof h; h.frames = 2; h.unixS = 1800000000u; h.lat_e7 = 430909000;
  ubx::dbd::seal(h, img + sizeof h); memcpy(img, &h, sizeof h);
  ubx::dbd::Header o{};
  TEST_ASSERT_TRUE(ubx::dbd::valid(img, sizeof img, o));
  TEST_ASSERT_EQUAL_UINT32(7, o.seq); TEST_ASSERT_EQUAL_INT32(430909000, o.lat_e7);
  const uint8_t* d = img + sizeof h;
  TEST_ASSERT_EQUAL(38, ubx::dbd::frameAt(d, h.len, 0));
  TEST_ASSERT_EQUAL(20, ubx::dbd::frameAt(d, h.len, 38));
  TEST_ASSERT_EQUAL(0, ubx::dbd::frameAt(d, h.len, 58));          // end of data
  img[sizeof h + 10] ^= 1;                                         // corrupt one data byte
  TEST_ASSERT_FALSE(ubx::dbd::valid(img, sizeof img, o));
  TEST_ASSERT_EQUAL(0, ubx::dbd::frameAt(d, h.len, 0));            // frame checksum catches it too
  memset(img, 0xFF, sizeof img);                                   // erased flash
  TEST_ASSERT_FALSE(ubx::dbd::valid(img, sizeof img, o));
}

static void test_mga_builders() {
  uint8_t b[40];
  TEST_ASSERT_EQUAL(40, ubx::cfgNavx5AckAiding(true, b));
  TEST_ASSERT_EQUAL_HEX8(0x02, b[0]); TEST_ASSERT_EQUAL_HEX8(0x00, b[2]); TEST_ASSERT_EQUAL_HEX8(0x04, b[3]);
  TEST_ASSERT_EQUAL(1, b[17]);
  TEST_ASSERT_EQUAL(8, ubx::cfgSbasAutoScan(b));
  TEST_ASSERT_EQUAL(1, b[0]); TEST_ASSERT_EQUAL(7, b[1]); TEST_ASSERT_EQUAL(3, b[2]);
  TEST_ASSERT_EQUAL(0, b[3]); TEST_ASSERT_EQUAL(0, b[4]); TEST_ASSERT_EQUAL(0, b[7]);
  TEST_ASSERT_EQUAL(20, ubx::mgaIniPosLlh(-10, 20, 30000, 5000000, b));
  TEST_ASSERT_EQUAL(1, b[0]); TEST_ASSERT_EQUAL_HEX8(0xF6, b[4]); TEST_ASSERT_EQUAL_HEX8(0xFF, b[7]);
  TEST_ASSERT_EQUAL(20, b[8]); TEST_ASSERT_EQUAL_HEX8(0x40, b[16]); TEST_ASSERT_EQUAL_HEX8(0x4B, b[17]);
}

static ubx::Pvt pvt(bool fix, uint8_t sv, uint32_t itow) {
  ubx::Pvt p; p.fixType = fix ? 3 : 0; p.gnssFixOk = fix; p.numSv = sv; p.itowMs = itow;
  p.latDeg = fix ? 43.09 : 0; p.hAccM = fix ? 5 : 40; return p;
}
static void test_fix_filter() {
  ubx::FixFilter f(1);
  TEST_ASSERT_EQUAL(0, f.update(pvt(false, 0, 0)).fixType);          // no fix yet: nothing to hold
  TEST_ASSERT_EQUAL(3, f.update(pvt(true, 5, 500)).fixType);
  const ubx::Pvt& h = f.update(pvt(false, 0, 1000));                  // single dropout: held
  TEST_ASSERT_EQUAL(3, h.fixType); TEST_ASSERT_EQUAL(5, h.numSv);
  TEST_ASSERT_EQUAL_UINT32(1000, h.itowMs);                           // time still advances
  TEST_ASSERT_EQUAL(3, f.update(pvt(true, 7, 1500)).fixType);         // alternating pattern stays fixed
  TEST_ASSERT_EQUAL(3, f.update(pvt(false, 0, 2000)).fixType);
  TEST_ASSERT_EQUAL(3, f.update(pvt(true, 7, 2500)).fixType);
  TEST_ASSERT_EQUAL(3, f.update(pvt(false, 0, 3000)).fixType);        // real outage: 1st epoch held...
  TEST_ASSERT_EQUAL(0, f.update(pvt(false, 0, 3500)).fixType);        // ...2nd reported as lost
  TEST_ASSERT_EQUAL(0, f.update(pvt(false, 0, 4000)).numSv);
  TEST_ASSERT_EQUAL_UINT32(3, f.held());
}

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
  RUN_TEST(test_dbd_image_roundtrip);
  RUN_TEST(test_mga_builders);
  RUN_TEST(test_fix_filter);
  return UNITY_END();
}
