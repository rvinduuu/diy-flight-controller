#pragma once
// =====================================================================
//  attitude.h  -  Mahony complementary filter
//
//  Gyro: fast and smooth, but drifts over time.
//  Accel: knows where "down" is, but is noisy and fooled by vibration.
//  The filter integrates the gyro, and nudges the result toward the
//  accel's idea of "down" a little every sample (Kp), and slowly learns
//  any leftover gyro bias (Ki).
//
//  Output quaternion q = rotation body -> earth (earth = North-East-Down).
//  No magnetometer, so yaw is relative and slowly drifts. That's normal:
//  angle mode only needs roll and pitch.
// =====================================================================
#include "imu.h"

namespace Attitude {
  void update(const ImuSample &s);   // flight task only, every sample
  void reset();                      // re-initialise from accel (any task)
  void resetYaw();                   // set heading to 0 (any task)
  void quaternion(float q[4]);       // w, x, y, z
  bool ready();

  // Helper: quaternion -> roll, pitch, yaw in degrees
  void toEuler(const float q[4], float &rollDeg, float &pitchDeg, float &yawDeg);
}
