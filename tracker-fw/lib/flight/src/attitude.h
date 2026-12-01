// Madgwick AHRS (MARG + IMU-only fallback). Pure C++, host-testable.
// Frame: body axes x,y,z (right-handed); accel in any unit (normalised), gyro in rad/s, mag in any unit.
// Output Euler angles follow aerospace ZYX: yaw (heading, from mag north), pitch, roll — degrees.
#pragma once
#include <stdint.h>

namespace flight {

class Madgwick {
 public:
  explicit Madgwick(float beta = 0.08f) : beta_(beta) {}
  void reset() { q0_ = 1; q1_ = q2_ = q3_ = 0; }
  void setBeta(float b) { beta_ = b; }
  // Full 9-DoF update. If |m| == 0 falls back to 6-DoF.
  void update(float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz, float dt);
  void updateImu(float gx, float gy, float gz, float ax, float ay, float az, float dt);
  // Initialise orientation directly from one accel (+mag) sample (fast convergence at boot).
  void initFrom(float ax, float ay, float az, float mx, float my, float mz);

  float rollDeg() const;
  float pitchDeg() const;
  float yawDeg() const;              // 0..360
  void quat(float& w, float& x, float& y, float& z) const { w = q0_; x = q1_; y = q2_; z = q3_; }
  // Rotate a body-frame vector into the earth frame (x = magnetic north, y = west, z = up).
  void toEarth(const float b[3], float e[3]) const;

 private:
  float beta_;
  float q0_ = 1, q1_ = 0, q2_ = 0, q3_ = 0;
};

// Rocket-frame attitude from an AHRS orientation and the body axis that points out of the nose.
//   elevationDeg : nose angle above the horizon (+90 = straight up)
//   tiltDeg      : nose angle off vertical (0 = straight up)
//   leanAzDeg    : compass direction (0..360, clockwise from north) the nose leans toward
//   spinDeg      : rotation about the long axis: azimuth of `faceAxis` around the nose, measured from the
//                  north direction projected perpendicular to the nose (east if the nose points north-horizontal)
struct RocketAttitude { float elevationDeg, tiltDeg, leanAzDeg, spinDeg; };
enum class Axis : uint8_t { PX = 0, NX, PY, NY, PZ, NZ };
void axisVec(Axis a, float v[3]);
const char* axisName(Axis a);
bool parseAxis(const char* s, Axis& out);
// Choose the body axis most aligned with "up" (accel reaction vector, any units).
Axis upAxisFromAccel(float ax, float ay, float az);
// faceAxis must be perpendicular to noseAxis (use defaultFace()).
Axis defaultFace(Axis nose);
RocketAttitude rocketAttitude(const Madgwick& m, Axis nose, Axis face);

// Hard-iron calibration accumulator: track min/max per axis while the user rotates the board.
struct MagCal {
  float minV[3] = {1e9f, 1e9f, 1e9f}, maxV[3] = {-1e9f, -1e9f, -1e9f};
  float offset[3] = {0, 0, 0}, scale[3] = {1, 1, 1};
  void reset();
  void add(float x, float y, float z);
  bool solve(float minSpan = 0.1f);   // computes offset/scale (soft-iron diagonal); false if span too small
  void apply(float& x, float& y, float& z) const;
};

}  // namespace flight
