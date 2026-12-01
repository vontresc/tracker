#include <unity.h>
#include <math.h>
#include <string.h>
#include "geo.h"

using namespace geo;

void setUp() {}
void tearDown() {}

static const Lla BASE = {43.0909, -89.3508, 260.0};

void test_same_point() {
  Look l = look(BASE, BASE);
  TEST_ASSERT_DOUBLE_WITHIN(1e-3, 0.0, l.slantM);
  TEST_ASSERT_DOUBLE_WITHIN(1e-6, 0.0, l.elevationDeg);
}

void test_due_north_1km() {
  Lla t = {BASE.latDeg + 1000.0 / 111132.0, BASE.lonDeg, BASE.altM};   // ~1 km north
  Look l = look(BASE, t);
  TEST_ASSERT_DOUBLE_WITHIN(0.1, 0.0, fmod(l.azimuthDeg + 0.05, 360.0) - 0.05);
  TEST_ASSERT_DOUBLE_WITHIN(5.0, 1000.0, l.groundM);
  TEST_ASSERT_DOUBLE_WITHIN(0.1, 0.0, l.elevationDeg);   // tiny curvature drop
}

void test_due_east() {
  Lla t = {BASE.latDeg, BASE.lonDeg + 0.02, BASE.altM};
  Look l = look(BASE, t);
  TEST_ASSERT_DOUBLE_WITHIN(0.1, 90.0, l.azimuthDeg);
}

void test_overhead_3km() {
  Lla t = {BASE.latDeg, BASE.lonDeg, BASE.altM + 3000.0};
  Look l = look(BASE, t);
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 90.0, l.elevationDeg);
  TEST_ASSERT_DOUBLE_WITHIN(0.5, 3000.0, l.slantM);
}

void test_45deg_elevation() {
  // 1 km north, 1 km up -> ~45 deg (earth curvature reduces slightly)
  Lla t = {BASE.latDeg + 1000.0 / 111132.0, BASE.lonDeg, BASE.altM + 1000.0};
  Look l = look(BASE, t);
  TEST_ASSERT_DOUBLE_WITHIN(0.2, 45.0, l.elevationDeg);
  TEST_ASSERT_DOUBLE_WITHIN(5.0, 1414.2, l.slantM);
}

void test_southwest_azimuth() {
  Lla t = {BASE.latDeg - 0.01, BASE.lonDeg - 0.01 / cos(BASE.latDeg * M_PI / 180.0), BASE.altM};
  Look l = look(BASE, t);
  TEST_ASSERT_DOUBLE_WITHIN(0.5, 225.0, l.azimuthDeg);
  TEST_ASSERT_EQUAL_STRING("SW", compassPoint(l.azimuthDeg));
}

void test_haversine_known() {
  // Madison WI -> Chicago O'Hare: great-circle ~174 km (python haversine cross-check)
  double d = haversineM(43.0731, -89.4012, 41.9786, -87.9048);
  TEST_ASSERT_DOUBLE_WITHIN(2000.0, 174000.0, d);
}

void test_baro() {
  TEST_ASSERT_DOUBLE_WITHIN(0.01, 0.0, baroAltitudeM(101325.0));
  TEST_ASSERT_DOUBLE_WITHIN(10.0, 1000.0, baroAltitudeM(89874.6));       // ISA 1 km
  TEST_ASSERT_DOUBLE_WITHIN(0.1, 102.86, baroAltitudeM(97700, 98900));   // 1200 Pa above a 989 hPa pad
}

void test_compass_points() {
  TEST_ASSERT_EQUAL_STRING("N", compassPoint(0));
  TEST_ASSERT_EQUAL_STRING("N", compassPoint(359));
  TEST_ASSERT_EQUAL_STRING("NNE", compassPoint(22.5));
  TEST_ASSERT_EQUAL_STRING("E", compassPoint(90));
  TEST_ASSERT_EQUAL_STRING("WNW", compassPoint(292.5));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_same_point);
  RUN_TEST(test_due_north_1km);
  RUN_TEST(test_due_east);
  RUN_TEST(test_overhead_3km);
  RUN_TEST(test_45deg_elevation);
  RUN_TEST(test_southwest_azimuth);
  RUN_TEST(test_haversine_known);
  RUN_TEST(test_baro);
  RUN_TEST(test_compass_points);
  return UNITY_END();
}
