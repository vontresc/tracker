#include <unity.h>
#include <math.h>
#include "survey.h"

void setUp() {}
void tearDown() {}

static void test_mean_and_gate() {
  nav::Survey s; s.start(10, 0);
  // good epochs scattered +-5 m north around 43.09; one bad epoch (4 sats) 1 km off must be ignored
  for (int i = 0; i < 20; i++) {
    double dn = (i % 2 ? 5.0 : -5.0) / 111320.0;
    TEST_ASSERT_FALSE(s.add(43.09 + dn, -89.35, 270 + (i % 2 ? 2 : -2), 9, 1.0f, 4.0f, i * 400));
  }
  s.add(43.10, -89.35, 100, 4, 1.0f, 4.0f, 8500);              // too few sats
  s.add(43.10, -89.35, 100, 9, 5.0f, 4.0f, 8600);              // HDOP too high
  s.add(43.10, -89.35, 100, 9, 1.0f, 40.0f, 8700);             // accuracy too poor
  TEST_ASSERT_TRUE(s.add(43.09, -89.35, 270, 9, 1.0f, 4.0f, 10000));   // duration reached -> done
  TEST_ASSERT_FALSE(s.running());
  TEST_ASSERT_EQUAL_UINT32(21, s.used());
  TEST_ASSERT_EQUAL_UINT32(24, s.seen());
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 43.09, s.lat());
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, -89.35, s.lon());
  TEST_ASSERT_DOUBLE_WITHIN(0.2, 270.0, s.alt());
  TEST_ASSERT_DOUBLE_WITHIN(0.3, 4.9, s.sigmaH());
  TEST_ASSERT_TRUE(s.ok(20)); TEST_ASSERT_FALSE(s.ok(60));
}

static void test_unknown_accuracy_uses_sats_and_hdop() {
  nav::Survey s; s.start(5, 1000);
  s.add(43.0, -89.0, 250, 8, 1.5f, -1.0f, 1500);
  s.add(43.0, -89.0, 250, 8, 3.5f, -1.0f, 2000);              // HDOP gate still applies
  TEST_ASSERT_EQUAL_UINT32(1, s.used());
  TEST_ASSERT_EQUAL_UINT32(1, s.elapsedS(2000));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_mean_and_gate);
  RUN_TEST(test_unknown_accuracy_uses_sats_and_hdop);
  return UNITY_END();
}
