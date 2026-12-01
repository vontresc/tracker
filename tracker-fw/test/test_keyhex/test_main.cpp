#include <unity.h>
#include <string.h>
#include "keyhex.h"

void setUp() {}
void tearDown() {}

void test_parse_roundtrip() {
  uint8_t k[16]; char s[33];
  TEST_ASSERT_TRUE(keyhex::parse("000102030405060708090a0b0c0d0e0f", k));
  for (int i = 0; i < 16; i++) TEST_ASSERT_EQUAL_HEX8(i, k[i]);
  keyhex::format(k, s);
  TEST_ASSERT_EQUAL_STRING("000102030405060708090a0b0c0d0e0f", s);
}

void test_parse_separators_and_case() {
  uint8_t k[16];
  TEST_ASSERT_TRUE(keyhex::parse("DE:AD:BE:EF 00-11-22-33 44 55 66 77 88 99 AA bb", k));
  TEST_ASSERT_EQUAL_HEX8(0xDE, k[0]); TEST_ASSERT_EQUAL_HEX8(0xBB, k[15]);
}

void test_parse_rejects() {
  uint8_t k[16]; memset(k, 0x5A, sizeof k);
  TEST_ASSERT_FALSE(keyhex::parse("0001", k));                                   // too short
  TEST_ASSERT_FALSE(keyhex::parse("000102030405060708090a0b0c0d0e0f00", k));     // too long
  TEST_ASSERT_FALSE(keyhex::parse("000102030405060708090a0b0c0d0e0", k));        // odd nibble
  TEST_ASSERT_FALSE(keyhex::parse("zz0102030405060708090a0b0c0d0e0f", k));       // bad char
  TEST_ASSERT_FALSE(keyhex::parse(nullptr, k));
  TEST_ASSERT_EQUAL_HEX8(0x5A, k[0]);                                            // untouched on failure
}

void test_fingerprint_stable_and_distinct() {
  uint8_t a[16] = {0}, b[16] = {0}; b[15] = 1;
  char fa[9], fa2[9], fb[9];
  keyhex::fingerprint(a, fa); keyhex::fingerprint(a, fa2); keyhex::fingerprint(b, fb);
  TEST_ASSERT_EQUAL(8, strlen(fa));
  TEST_ASSERT_EQUAL_STRING(fa, fa2);
  TEST_ASSERT_NOT_EQUAL(0, strcmp(fa, fb));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_parse_roundtrip);
  RUN_TEST(test_parse_separators_and_case);
  RUN_TEST(test_parse_rejects);
  RUN_TEST(test_fingerprint_stable_and_distinct);
  return UNITY_END();
}
