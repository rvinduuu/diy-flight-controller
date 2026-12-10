#pragma once
// =====================================================================
//  params.h  -  live-tunable settings, saved in flash (NVS)
//
//  Every setting the configurator can change is ONE row in the table in
//  params.cpp. The configurator asks the board for that table and builds
//  its UI from it, so adding a setting here makes it appear there.
// =====================================================================
#include <Arduino.h>

// All tunable values. Code reads these directly (g_set.attKp, ...).
struct Settings {
  int32_t imuOrient;     // index into the board-orientation table (imu.cpp)
  int32_t gyroLpf;       // 0..3 -> 184 / 92 / 41 / 20 Hz
  int32_t accLpf;        // 0..3 -> 99 / 45 / 21 / 10 Hz
  float   gyroCalP2P;    // deg/s, max wobble allowed during gyro calibration
  float   attKp;         // attitude estimator: accel correction strength
  float   attKi;         // attitude estimator: gyro drift correction
  int32_t rcMap;         // channel order: 0 AETR, 1 TAER
  int32_t rcDeadband;    // us
  int32_t rcTimeoutMs;   // ms without frames = link lost
  int32_t rcRevRoll, rcRevPitch, rcRevYaw, rcRevThrottle;   // 0 normal, 1 reversed
  int32_t armChannel;    // 1..16
  int32_t armThreshold;  // us
  float   motorIdle;     // % while armed
  float   motorTestMax;  // % cap for motor test
  // Rate PID (see control.cpp for units)
  float   pidRollP, pidRollI, pidRollD;
  float   pidPitchP, pidPitchI, pidPitchD;
  float   pidYawP, pidYawI, pidYawD;
  // Angle mode
  float   angleP;        // deg/s of correction per deg of angle error
  float   angleMax;      // deg of tilt at full stick
  float   angleRateMax;  // deg/s max rotation rate the angle loop asks for
  float   yawRate;       // deg/s at full yaw stick
  // Limits / filters
  float   throttleMax;   // % : full stick gives this much throttle
  float   pidLimit;      // max correction per axis (motor fraction)
  float   iLimit;        // max I-term (motor fraction)
  float   dtermLpfHz;    // D-term low-pass
  // Level trim (board not perfectly flat on the frame)
  float   trimRoll, trimPitch;   // deg, subtracted from the attitude
  int32_t ledPin;        // RGB status LED: 0 GPIO48, 1 GPIO38, 2 off
  // Lighting (ledpatterns.h)
  int32_t ledMode;       // in-flight pattern
  int32_t ledColor1, ledColor2;   // 0xRRGGBB
  float   ledBright;     // % of full brightness
  float   ledSpeed;      // % of normal pattern speed
  float   failsafeDelay; // s: link lost this long while armed -> disarm (level + hold throttle until then)
  float   crashAngle;
  // Gyro filters for the PID (filters.cpp)
  int32_t dnEnable;      // dynamic notch on/off
  float   dnMinHz, dnMaxHz, dnQ;
  int32_t dnCount;       // notches per axis, 1..3
  float   yawLpfHz;      // 0 = off    // deg; tilted beyond this for 250 ms while armed = disarm (0 = off)
};
extern Settings g_set;

enum class PType : uint8_t { Float, Int, Enum, Color };   // Color: 0xRRGGBB in an int32

struct Param {
  const char *key;      // short id, also the NVS key (max 15 chars)
  const char *label;    // shown in the configurator
  const char *group;    // card title the setting is grouped under
  const char *tab;      // "config", "rx" or "pid": configurator tab
  PType       type;
  void       *ptr;      // -> field in g_set (float* or int32_t*)
  float       min, max, step, def;
  const char *options;  // Enum only: "first|second|third"
  const char *row;      // optional: grid row label (e.g. "Roll")
  const char *col;      // optional: grid column label (e.g. "P")
  const char *help;     // one-line description
  void      (*onChange)();  // called after the value changes (may be null)
};

namespace Params {
  void         begin();                 // load from flash (defaults if missing)
  int          count();
  const Param &at(int i);
  const Param *find(const char *key);
  float        get(const Param &p);
  float        set(const Param &p, float v);  // clamps, applies; returns new value
  bool         save();                  // write all to flash
  void         loadDefaults();          // reset all (not saved until save())
  bool         dirty();                 // changed since last save/load
}
