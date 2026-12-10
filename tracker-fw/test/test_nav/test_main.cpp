#include <unity.h>
#include <string.h>
#include "nav.h"

using namespace nav;

void setUp() {}
void tearDown() {}

static char b[32];

void test_distance_imperial() {
  fmtDistance(100.0, Units::Imperial, b, sizeof b);   TEST_ASSERT_EQUAL_STRING("328 ft", b);
  fmtDistance(804.0, Units::Imperial, b, sizeof b);   TEST_ASSERT_EQUAL_STRING("2638 ft", b);   // just under 0.5 mi
  fmtDistance(805.0, Units::Imperial, b, sizeof b);   TEST_ASSERT_EQUAL_STRING("0.50 mi", b);
  fmtDistance(16093.44, Units::Imperial, b, sizeof b); TEST_ASSERT_EQUAL_STRING("10.00 mi", b);
  fmtDistance(321869.0, Units::Imperial, b, sizeof b); TEST_ASSERT_EQUAL_STRING("200 mi", b);
  fmtDistance(-100.0, Units::Imperial, b, sizeof b);  TEST_ASSERT_EQUAL_STRING("328 ft", b);
}

void test_distance_metric() {
  fmtDistance(850.4, Units::Metric, b, sizeof b);   TEST_ASSERT_EQUAL_STRING("850 m", b);
  fmtDistance(1234.0, Units::Metric, b, sizeof b);  TEST_ASSERT_EQUAL_STRING("1.23 km", b);
  fmtDistance(150000, Units::Metric, b, sizeof b);  TEST_ASSERT_EQUAL_STRING("150 km", b);
}

void test_altitude_height_speed() {
  fmtAltitude(3048.0, Units::Imperial, b, sizeof b); TEST_ASSERT_EQUAL_STRING("10000 ft", b);
  fmtAltitude(376.4, Units::Metric, b, sizeof b);    TEST_ASSERT_EQUAL_STRING("376 m", b);
  fmtHeight(3.66, Units::Imperial, b, sizeof b);     TEST_ASSERT_EQUAL_STRING("+12 ft", b);
  fmtHeight(-2.6, Units::Metric, b, sizeof b);       TEST_ASSERT_EQUAL_STRING("-3 m", b);
  fmtHeight(0.1, Units::Metric, b, sizeof b);        TEST_ASSERT_EQUAL_STRING("+0 m", b);
  fmtSpeed(44.704, Units::Imperial, b, sizeof b);    TEST_ASSERT_EQUAL_STRING("100 mph", b);
  fmtSpeed(5.44, Units::Metric, b, sizeof b);        TEST_ASSERT_EQUAL_STRING("5.4 m/s", b);
}

void test_parse_units_and_mode() {
  Units u; PosMode m;
  TEST_ASSERT_TRUE(parseUnits("metric", u));  TEST_ASSERT_EQUAL((int)Units::Metric, (int)u);
  TEST_ASSERT_TRUE(parseUnits("IMPERIAL", u)); TEST_ASSERT_EQUAL((int)Units::Imperial, (int)u);
  TEST_ASSERT_FALSE(parseUnits("furlongs", u));
  TEST_ASSERT_TRUE(parseMode("fixed", m));    TEST_ASSERT_EQUAL((int)PosMode::FixedOnly, (int)m);
  TEST_ASSERT_FALSE(parseMode("", m));
}

void test_parse_lat_lon_alt() {
  double la, lo, al;
  TEST_ASSERT_TRUE(parseLatLonAlt("43.0909 -89.3508 260", la, lo, al));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 43.0909, la); TEST_ASSERT_DOUBLE_WITHIN(1e-9, -89.3508, lo);
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 260.0, al);
  TEST_ASSERT_TRUE(parseLatLonAlt("43.0909 -89.3508", la, lo, al));  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, al);
  TEST_ASSERT_TRUE(parseLatLonAlt("  1 2 3 \r\n", la, lo, al));
  TEST_ASSERT_FALSE(parseLatLonAlt("91 0 0", la, lo, al));
  TEST_ASSERT_FALSE(parseLatLonAlt("0 181", la, lo, al));
  TEST_ASSERT_FALSE(parseLatLonAlt("43.09", la, lo, al));
  TEST_ASSERT_FALSE(parseLatLonAlt("43.09 -89.35 260 extra", la, lo, al));
  TEST_ASSERT_FALSE(parseLatLonAlt("abc def", la, lo, al));
}

void test_resolve_auto() {
  BasePosition p; geo::Lla o;
  TEST_ASSERT_EQUAL((int)PosSource::None, (int)p.resolve(1000, o));
  p.setFixed(1, 2, 3);
  TEST_ASSERT_EQUAL((int)PosSource::Fixed, (int)p.resolve(1000, o));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1.0, o.latDeg);
  p.updateGps(10, 20, 30, 1000);
  TEST_ASSERT_EQUAL((int)PosSource::GpsLive, (int)p.resolve(2000, o));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 10.0, o.latDeg);
  TEST_ASSERT_EQUAL((int)PosSource::Fixed, (int)p.resolve(1000 + BasePosition::kLiveMs, o));   // GPS stale -> fixed wins
  p.clearFixed();
  TEST_ASSERT_EQUAL((int)PosSource::GpsStale, (int)p.resolve(1000 + BasePosition::kLiveMs, o));
}

void test_resolve_modes() {
  BasePosition p; geo::Lla o;
  p.setFixed(1, 2, 3); p.updateGps(10, 20, 30, 0);
  p.setMode(PosMode::FixedOnly);
  TEST_ASSERT_EQUAL((int)PosSource::Fixed, (int)p.resolve(100, o));
  p.setMode(PosMode::GpsOnly);
  TEST_ASSERT_EQUAL((int)PosSource::GpsLive, (int)p.resolve(100, o));
  TEST_ASSERT_EQUAL((int)PosSource::GpsStale, (int)p.resolve(60000, o));
  p.clearFixed(); p.setMode(PosMode::FixedOnly);
  TEST_ASSERT_EQUAL((int)PosSource::None, (int)p.resolve(100, o));
}

void test_resolve_millis_wrap() {
  BasePosition p; geo::Lla o;
  p.updateGps(10, 20, 30, 0xFFFFFF00u);
  TEST_ASSERT_EQUAL((int)PosSource::GpsLive, (int)p.resolve(0x00000100u, o));   // 512 ms later, across wrap
}

void test_relative_bearing() {
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 0.0, relativeBearing(90, 90));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 30.0, relativeBearing(120, 90));     // target right of heading
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, -30.0, relativeBearing(60, 90));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 20.0, relativeBearing(10, 350));     // across north
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, -20.0, relativeBearing(350, 10));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 180.0, relativeBearing(270, 90));    // straight behind = +180, never -180
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 180.0, relativeBearing(90, 270));
}

void test_radar_scale() {
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 50.0, radarScale(0));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 100.0, radarScale(46));      // 46 * 1.1 = 50.6 -> next ring
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 1000.0, radarScale(800));
  TEST_ASSERT_DOUBLE_WITHIN(1e-9, 5e5, radarScale(4e5));
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 1.1e6, radarScale(1e6));     // beyond the table: 10% headroom
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_distance_imperial);
  RUN_TEST(test_distance_metric);
  RUN_TEST(test_altitude_height_speed);
  RUN_TEST(test_parse_units_and_mode);
  RUN_TEST(test_parse_lat_lon_alt);
  RUN_TEST(test_resolve_auto);
  RUN_TEST(test_resolve_modes);
  RUN_TEST(test_resolve_millis_wrap);
  RUN_TEST(test_relative_bearing);
  RUN_TEST(test_radar_scale);
  return UNITY_END();
}
