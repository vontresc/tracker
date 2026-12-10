#include <unity.h>
#include <string.h>
#include <stdio.h>
#include "nmea_sky.h"

using namespace nav;
void setUp() {}
void tearDown() {}

static void feed(NmeaSky& k, const char* s) { while (*s) k.feed(*s++); }
// XOR checksum of the body between '$' and '*', appended as *HH\r\n
static void line(NmeaSky& k, const char* body) {
  unsigned ck = 0; for (const char* p = body; *p; p++) ck ^= (unsigned char)*p;
  char b[128]; snprintf(b, sizeof b, "$%s*%02X\r\n", body, ck); feed(k, b);
}

void test_gsv_real_l76k_lines() {          // captured from the T-Echo's L76K, checksums as sent
  NmeaSky k; k.setClock(1000);
  feed(k, "$GPGSV,1,1,03,03,,,25,17,,,19,19,,,25,0*63\r\n");
  feed(k, "$BDGSV,1,1,01,37,,,31,0*73\r\n");
  feed(k, "$GLGSV,1,1,03,86,,,31,77,,,25,79,,,31,0*7D\r\n");
  SkySat s[10]; int n = k.list(s, 10, 1500);
  TEST_ASSERT_EQUAL(7, n);
  TEST_ASSERT_EQUAL_CHAR('G', s[0].sys); TEST_ASSERT_EQUAL(3, s[0].prn); TEST_ASSERT_EQUAL(25, s[0].cno); TEST_ASSERT_EQUAL(-91, s[0].el);
  TEST_ASSERT_EQUAL_CHAR('B', s[3].sys); TEST_ASSERT_EQUAL(37, s[3].prn); TEST_ASSERT_EQUAL(31, s[3].cno);
  TEST_ASSERT_EQUAL_CHAR('R', s[4].sys); TEST_ASSERT_EQUAL(86, s[4].prn);
  TEST_ASSERT_EQUAL(0, k.badChecksums());
}

void test_gsa_marks_used_by_system_id() {
  NmeaSky k; k.setClock(1000);
  line(k, "GPGSV,1,1,02,03,45,100,40,17,30,200,35,0");
  line(k, "GLGSV,1,1,01,03,60,50,30,0");                       // GLONASS 3 has the same PRN as GPS 3
  line(k, "GNGSA,A,3,03,,,,,,,,,,,,2.0,1.1,1.7,1");            // system 1 = GPS: only GPS 3 is used
  SkySat s[5]; int n = k.list(s, 5, 1200);
  TEST_ASSERT_EQUAL(3, n);
  TEST_ASSERT_TRUE(s[0].used);  TEST_ASSERT_EQUAL(45, s[0].el);
  TEST_ASSERT_FALSE(s[1].used);
  TEST_ASSERT_FALSE(s[2].used); TEST_ASSERT_EQUAL_CHAR('R', s[2].sys);
}

void test_bad_checksum_and_staleness() {
  NmeaSky k; k.setClock(0);
  feed(k, "$GPGSV,1,1,01,05,,,30,0*00\r\n");                   // wrong checksum: ignored, counted
  TEST_ASSERT_EQUAL(1, k.badChecksums());
  line(k, "GPGSV,1,1,01,05,,,30,0");
  SkySat s[2];
  TEST_ASSERT_EQUAL(1, k.list(s, 2, 4000));
  TEST_ASSERT_EQUAL(0, k.list(s, 2, 6000));                    // not refreshed for > 5 s: dropped
  NmeaSky k2; k2.setClock(0);
  line(k2, "GPGSV,1,1,01,06,,,,0");                           // heard in GSV but no signal: not listed
  TEST_ASSERT_EQUAL(0, k2.list(s, 2, 100));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_gsv_real_l76k_lines);
  RUN_TEST(test_gsa_marks_used_by_system_id);
  RUN_TEST(test_bad_checksum_and_staleness);
  return UNITY_END();
}
