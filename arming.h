#pragma once
// =====================================================================
//  arming.h  -  arm/disarm, safety checks, failsafe, motor test
//
//  Arming needs ALL of these (each has a flag bit, shown in the
//  configurator so you can see exactly why it won't arm):
//    link up, throttle low, arm switch seen OFF since boot/failsafe,
//    gyro calibrated, IMU healthy, accel calibrated, roughly level,
//    no calibration or motor test running, 2 s after boot.
//  Disarm: arm switch OFF, link lost (failsafe), IMU fault, or the
//  configurator's Disarm button.
//
//  When armed, control.cpp (angle mode) drives the motors.
// =====================================================================
#include <Arduino.h>
#include "imu.h"
#include "rc.h"

enum ArmBlock : uint16_t {
  AB_NO_LINK     = 1 << 0,
  AB_THROTTLE    = 1 << 1,
  AB_SWITCH      = 1 << 2,   // arm switch must be seen OFF first
  AB_GYRO_CAL    = 1 << 3,
  AB_IMU         = 1 << 4,
  AB_ACC_CAL     = 1 << 5,
  AB_ANGLE       = 1 << 6,
  AB_MOTOR_TEST  = 1 << 7,
  AB_CALIBRATING = 1 << 8,
  AB_BOOT        = 1 << 9,
  AB_MOTORS      = 1 << 10,  // DShot output failed to start
};

enum class DisarmReason : uint8_t { None, Switch, Failsafe, ImuFault, Command, Crash };

namespace Arming {
  // Flight task, every loop: update state and fill the motor commands.
  void update(const ImuSample &imu, float rollDeg, float pitchDeg, uint16_t dshotOut[4]);

  bool         armed();
  uint16_t     blockers();          // ArmBlock bits (0 = would arm now)
  DisarmReason lastDisarm();
  // Radio link while armed (since the last arm): dropouts ridden through
  // by the failsafe delay, and the longest gap between frames.
  struct LinkStats { uint32_t drops; uint32_t maxGapMs; uint32_t armedMs; };
  LinkStats linkStats();
  bool inFailsafe();                // armed, link lost, within the delay
  uint32_t     armCount();

  // Motor test (props OFF!). Values 0..1000 = 0..100.0 % of the allowed
  // range, capped at motor_test_max. Must be resent at least every
  // second or all motors stop. Refused while armed. Any task.
  bool setMotorTest(const uint16_t permille[4]);
  void stopMotorTest();
  bool motorTestActive();

  void setMotorsOk(bool ok);
  void requestDisarm();             // any task (configurator "Disarm" button)
  void failNow();                   // flight task: IMU read failed -> disarm + stop
}
