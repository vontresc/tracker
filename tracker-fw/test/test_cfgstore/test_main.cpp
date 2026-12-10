#include <unity.h>
#include <string.h>
#include "cfgstore.h"

using namespace cfgstore;
void setUp() {}
void tearDown() {}

struct Cfg { uint16_t id; uint8_t slot; char name[17]; float freq; };

static void image(uint8_t page[4096], const Cfg& c, uint32_t seq, uint16_t ver = 1) {
  memset(page, 0xFF, 4096); buildImage(&c, sizeof c, ver, seq, page);
}

static void test_roundtrip_validates() {
  Cfg c{0x0002, 1, "wisblock", 923.0f}; uint8_t p[4096]; image(p, c, 7);
  uint32_t seq = 0;
  TEST_ASSERT_TRUE(validate(p, sizeof c, 1, seq)); TEST_ASSERT_EQUAL_UINT32(7, seq);
  Cfg back; memcpy(&back, p + sizeof(Header), sizeof back);
  TEST_ASSERT_EQUAL_HEX16(0x0002, back.id); TEST_ASSERT_EQUAL_STRING("wisblock", back.name);
}

static void test_rejects_blank_corrupt_and_mismatch() {
  uint8_t p[4096]; memset(p, 0xFF, sizeof p); uint32_t s;
  TEST_ASSERT_FALSE(validate(p, sizeof(Cfg), 1, s));               // erased flash
  Cfg c{1, 0, "rocket", 923.0f}; image(p, c, 3);
  p[sizeof(Header) + 2] ^= 0x01;                                   // one flipped payload bit
  TEST_ASSERT_FALSE(validate(p, sizeof(Cfg), 1, s));
  image(p, c, 3);
  TEST_ASSERT_FALSE(validate(p, sizeof(Cfg), 2, s));               // schema version changed
  TEST_ASSERT_FALSE(validate(p, sizeof(Cfg) - 4, 1, s));           // struct size changed
  image(p, c, 3); p[sizeof(Header) - 1] ^= 0x80;                   // corrupt stored CRC
  TEST_ASSERT_FALSE(validate(p, sizeof(Cfg), 1, s));
}

static void test_choose_newest_and_wrap() {
  TEST_ASSERT_EQUAL(-1, choose(false, 0, false, 0));
  TEST_ASSERT_EQUAL(0, choose(true, 5, false, 9));
  TEST_ASSERT_EQUAL(1, choose(false, 5, true, 9));
  TEST_ASSERT_EQUAL(1, choose(true, 5, true, 6));
  TEST_ASSERT_EQUAL(0, choose(true, 6, true, 5));
  TEST_ASSERT_EQUAL(1, choose(true, 0xFFFFFFFFu, true, 0));        // seq wrap: 0 is newer
}

// Simulate the A/B write sequence with an interrupted save: the old copy must survive.
static void test_power_cut_keeps_previous() {
  static uint8_t A[4096], B[4096]; memset(A, 0xFF, 4096); memset(B, 0xFF, 4096);
  Cfg v1{0x0002, 1, "wisblock", 923.0f}; image(A, v1, 1);         // saved to A
  Cfg v2 = v1; v2.slot = 2;
  image(B, v2, 2); B[sizeof(Header) + 5] = 0x00;                   // save to B cut short mid-program
  uint32_t sa, sb; bool oa = validate(A, sizeof(Cfg), 1, sa), ob = validate(B, sizeof(Cfg), 1, sb);
  TEST_ASSERT_TRUE(oa); TEST_ASSERT_FALSE(ob);
  TEST_ASSERT_EQUAL(0, choose(oa, sa, ob, sb));                    // falls back to v1 on A
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_roundtrip_validates);
  RUN_TEST(test_rejects_blank_corrupt_and_mismatch);
  RUN_TEST(test_choose_newest_and_wrap);
  RUN_TEST(test_power_cut_keeps_previous);
  return UNITY_END();
}
