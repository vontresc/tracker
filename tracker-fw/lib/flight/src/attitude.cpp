#include "attitude.h"
#include <math.h>
#include <string.h>

namespace flight {

static inline float invSqrt(float x) { return 1.0f / sqrtf(x); }
static constexpr float kRad2Deg = 57.29577951308232f;

void Madgwick::updateImu(float gx, float gy, float gz, float ax, float ay, float az, float dt) {
  float q0 = q0_, q1 = q1_, q2 = q2_, q3 = q3_;
  float qd0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  float qd1 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  float qd2 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  float qd3 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);
  float an = ax * ax + ay * ay + az * az;
  if (an > 0.0f) {
    float r = invSqrt(an); ax *= r; ay *= r; az *= r;
    float _2q0 = 2 * q0, _2q1 = 2 * q1, _2q2 = 2 * q2, _2q3 = 2 * q3, _4q0 = 4 * q0, _4q1 = 4 * q1, _4q2 = 4 * q2;
    float _8q1 = 8 * q1, _8q2 = 8 * q2, q0q0 = q0 * q0, q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;
    float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
    float s1 = _4q1 * q3q3 - _2q3 * ax + 4 * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
    float s2 = 4 * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
    float s3 = 4 * q1q1 * q3 - _2q1 * ax + 4 * q2q2 * q3 - _2q2 * ay;
    float sn = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
    if (sn > 0) { r = invSqrt(sn); s0 *= r; s1 *= r; s2 *= r; s3 *= r; }
    qd0 -= beta_ * s0; qd1 -= beta_ * s1; qd2 -= beta_ * s2; qd3 -= beta_ * s3;
  }
  q0 += qd0 * dt; q1 += qd1 * dt; q2 += qd2 * dt; q3 += qd3 * dt;
  float r = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0_ = q0 * r; q1_ = q1 * r; q2_ = q2 * r; q3_ = q3 * r;
}

void Madgwick::update(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz, float dt) {
  float mn = mx * mx + my * my + mz * mz;
  if (mn <= 0.0f) { updateImu(gx, gy, gz, ax, ay, az, dt); return; }
  float q0 = q0_, q1 = q1_, q2 = q2_, q3 = q3_;
  float qd0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
  float qd1 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
  float qd2 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
  float qd3 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);
  float an = ax * ax + ay * ay + az * az;
  if (an > 0.0f) {
    float r = invSqrt(an); ax *= r; ay *= r; az *= r;
    r = invSqrt(mn); mx *= r; my *= r; mz *= r;
    float _2q0mx = 2 * q0 * mx, _2q0my = 2 * q0 * my, _2q0mz = 2 * q0 * mz, _2q1mx = 2 * q1 * mx;
    float _2q0 = 2 * q0, _2q1 = 2 * q1, _2q2 = 2 * q2, _2q3 = 2 * q3, _2q0q2 = 2 * q0 * q2, _2q2q3 = 2 * q2 * q3;
    float q0q0 = q0 * q0, q0q1 = q0 * q1, q0q2 = q0 * q2, q0q3 = q0 * q3, q1q1 = q1 * q1, q1q2 = q1 * q2;
    float q1q3 = q1 * q3, q2q2 = q2 * q2, q2q3 = q2 * q3, q3q3 = q3 * q3;
    float hx = mx * q0q0 - _2q0my * q3 + _2q0mz * q2 + mx * q1q1 + _2q1 * my * q2 + _2q1 * mz * q3 - mx * q2q2 - mx * q3q3;
    float hy = _2q0mx * q3 + my * q0q0 - _2q0mz * q1 + _2q1mx * q2 - my * q1q1 + my * q2q2 + _2q2 * mz * q3 - my * q3q3;
    float _2bx = sqrtf(hx * hx + hy * hy);
    float _2bz = -_2q0mx * q2 + _2q0my * q1 + mz * q0q0 + _2q1mx * q3 - mz * q1q1 + _2q2 * my * q3 - mz * q2q2 + mz * q3q3;
    float _4bx = 2 * _2bx, _4bz = 2 * _2bz;
    float s0 = -_2q2 * (2 * q1q3 - _2q0q2 - ax) + _2q1 * (2 * q0q1 + _2q2q3 - ay) - _2bz * q2 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) +
               (-_2bx * q3 + _2bz * q1) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + _2bx * q2 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
    float s1 = _2q3 * (2 * q1q3 - _2q0q2 - ax) + _2q0 * (2 * q0q1 + _2q2q3 - ay) - 4 * q1 * (1 - 2 * q1q1 - 2 * q2q2 - az) +
               _2bz * q3 * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (_2bx * q2 + _2bz * q0) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
               (_2bx * q3 - _4bz * q1) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
    float s2 = -_2q0 * (2 * q1q3 - _2q0q2 - ax) + _2q3 * (2 * q0q1 + _2q2q3 - ay) - 4 * q2 * (1 - 2 * q1q1 - 2 * q2q2 - az) +
               (-_4bx * q2 - _2bz * q0) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) + (_2bx * q1 + _2bz * q3) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) +
               (_2bx * q0 - _4bz * q2) * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
    float s3 = _2q1 * (2 * q1q3 - _2q0q2 - ax) + _2q2 * (2 * q0q1 + _2q2q3 - ay) + (-_4bx * q3 + _2bz * q1) * (_2bx * (0.5f - q2q2 - q3q3) + _2bz * (q1q3 - q0q2) - mx) +
               (-_2bx * q0 + _2bz * q2) * (_2bx * (q1q2 - q0q3) + _2bz * (q0q1 + q2q3) - my) + _2bx * q1 * (_2bx * (q0q2 + q1q3) + _2bz * (0.5f - q1q1 - q2q2) - mz);
    float sn = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
    if (sn > 0) { r = invSqrt(sn); s0 *= r; s1 *= r; s2 *= r; s3 *= r; }
    qd0 -= beta_ * s0; qd1 -= beta_ * s1; qd2 -= beta_ * s2; qd3 -= beta_ * s3;
  }
  q0 += qd0 * dt; q1 += qd1 * dt; q2 += qd2 * dt; q3 += qd3 * dt;
  float r = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0_ = q0 * r; q1_ = q1 * r; q2_ = q2 * r; q3_ = q3 * r;
}

void Madgwick::initFrom(float ax, float ay, float az, float mx, float my, float mz) {
  float roll = atan2f(ay, az);
  float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
  float yaw = 0;
  if (mx * mx + my * my + mz * mz > 0) {
    float sr = sinf(roll), cr = cosf(roll), sp = sinf(pitch), cp = cosf(pitch);
    float bx = mx * cp + my * sr * sp + mz * cr * sp;
    float by = my * cr - mz * sr;
    yaw = atan2f(-by, bx);
  }
  float cy = cosf(yaw * 0.5f), sy = sinf(yaw * 0.5f), cpp = cosf(pitch * 0.5f), spp = sinf(pitch * 0.5f);
  float crr = cosf(roll * 0.5f), srr = sinf(roll * 0.5f);
  q0_ = crr * cpp * cy + srr * spp * sy;
  q1_ = srr * cpp * cy - crr * spp * sy;
  q2_ = crr * spp * cy + srr * cpp * sy;
  q3_ = crr * cpp * sy - srr * spp * cy;
}

float Madgwick::rollDeg() const { return atan2f(q0_ * q1_ + q2_ * q3_, 0.5f - q1_ * q1_ - q2_ * q2_) * kRad2Deg; }
float Madgwick::pitchDeg() const {
  float v = -2.0f * (q1_ * q3_ - q0_ * q2_);
  if (v > 1) v = 1; if (v < -1) v = -1;
  return asinf(v) * kRad2Deg;
}
float Madgwick::yawDeg() const {
  float y = atan2f(q1_ * q2_ + q0_ * q3_, 0.5f - q2_ * q2_ - q3_ * q3_) * kRad2Deg;
  return y < 0 ? y + 360.0f : y;
}

void Madgwick::toEarth(const float b[3], float e[3]) const {
  const float w = q0_, x = q1_, y = q2_, z = q3_;
  const float r00 = 1 - 2 * (y * y + z * z), r01 = 2 * (x * y - w * z), r02 = 2 * (x * z + w * y);
  const float r10 = 2 * (x * y + w * z), r11 = 1 - 2 * (x * x + z * z), r12 = 2 * (y * z - w * x);
  const float r20 = 2 * (x * z - w * y), r21 = 2 * (y * z + w * x), r22 = 1 - 2 * (x * x + y * y);
  e[0] = r00 * b[0] + r01 * b[1] + r02 * b[2];
  e[1] = r10 * b[0] + r11 * b[1] + r12 * b[2];
  e[2] = r20 * b[0] + r21 * b[1] + r22 * b[2];
}

void axisVec(Axis a, float v[3]) {
  v[0] = v[1] = v[2] = 0;
  int i = (int)a / 2; v[i] = ((int)a % 2) ? -1.0f : 1.0f;
}
const char* axisName(Axis a) { static const char* n[] = {"+X", "-X", "+Y", "-Y", "+Z", "-Z"}; return n[(int)a % 6]; }
bool parseAxis(const char* s, Axis& out) {
  for (int i = 0; i < 6; i++) if (s && !strcmp(s, axisName((Axis)i))) { out = (Axis)i; return true; }
  return false;
}
Axis upAxisFromAccel(float ax, float ay, float az) {
  float v[3] = {ax, ay, az}; int best = 0;
  for (int i = 1; i < 3; i++) if (fabsf(v[i]) > fabsf(v[best])) best = i;
  return (Axis)(best * 2 + (v[best] < 0 ? 1 : 0));
}
Axis defaultFace(Axis nose) {
  int i = (int)nose / 2;               // nose on X -> face +Z ; on Y -> face +Z ; on Z -> face +X
  return i == 2 ? Axis::PX : Axis::PZ;
}

static float compassAz(const float e[3]) {   // earth x = north, y = west  ->  clockwise-from-north
  float a = atan2f(-e[1], e[0]) * kRad2Deg;
  return a < 0 ? a + 360.0f : a;
}

RocketAttitude rocketAttitude(const Madgwick& m, Axis nose, Axis face) {
  float nb[3], fb[3], n[3], f[3];
  axisVec(nose, nb); axisVec(face, fb);
  m.toEarth(nb, n); m.toEarth(fb, f);
  RocketAttitude r;
  float nz = n[2] > 1 ? 1 : n[2] < -1 ? -1 : n[2];
  r.elevationDeg = asinf(nz) * kRad2Deg;
  r.tiltDeg = 90.0f - r.elevationDeg;
  float h = sqrtf(n[0] * n[0] + n[1] * n[1]);
  r.leanAzDeg = h > 1e-3f ? compassAz(n) : 0.0f;
  // spin: reference = north projected perpendicular to the nose (east if degenerate)
  float ref[3] = {1, 0, 0};
  float d = ref[0] * n[0] + ref[1] * n[1] + ref[2] * n[2];
  float pr[3] = {ref[0] - d * n[0], ref[1] - d * n[1], ref[2] - d * n[2]};
  float pl = sqrtf(pr[0] * pr[0] + pr[1] * pr[1] + pr[2] * pr[2]);
  if (pl < 0.2f) { float east[3] = {0, -1, 0}; d = east[1] * n[1]; pr[0] = -d * n[0]; pr[1] = east[1] - d * n[1]; pr[2] = -d * n[2];
                   pl = sqrtf(pr[0] * pr[0] + pr[1] * pr[1] + pr[2] * pr[2]); }
  for (int i = 0; i < 3; i++) pr[i] /= pl;
  // angle from pr to f around n (right-hand about the nose)
  float cr[3] = {pr[1] * f[2] - pr[2] * f[1], pr[2] * f[0] - pr[0] * f[2], pr[0] * f[1] - pr[1] * f[0]};
  float sn = cr[0] * n[0] + cr[1] * n[1] + cr[2] * n[2];
  float cs = pr[0] * f[0] + pr[1] * f[1] + pr[2] * f[2];
  float sp = atan2f(sn, cs) * kRad2Deg;
  r.spinDeg = sp < 0 ? sp + 360.0f : sp;
  return r;
}

void MagCal::reset() { *this = MagCal(); }
void MagCal::add(float x, float y, float z) {
  const float v[3] = {x, y, z};
  for (int i = 0; i < 3; i++) { if (v[i] < minV[i]) minV[i] = v[i]; if (v[i] > maxV[i]) maxV[i] = v[i]; }
}
bool MagCal::solve(float minSpan) {
  float span[3], avg = 0;
  for (int i = 0; i < 3; i++) { span[i] = (maxV[i] - minV[i]) / 2; if (span[i] < minSpan) return false; avg += span[i]; }
  avg /= 3;
  for (int i = 0; i < 3; i++) { offset[i] = (maxV[i] + minV[i]) / 2; scale[i] = avg / span[i]; }
  return true;
}
void MagCal::apply(float& x, float& y, float& z) const {
  x = (x - offset[0]) * scale[0]; y = (y - offset[1]) * scale[1]; z = (z - offset[2]) * scale[2];
}

}  // namespace flight
