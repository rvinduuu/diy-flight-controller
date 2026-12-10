#pragma once
// =====================================================================
//  imu.h  -  MPU6500 / MPU9250 SPI driver, interrupt driven, 1 kHz
// =====================================================================
#include <Arduino.h>
#include "config.h"

// One sensor sample, already scaled, de-biased and rotated into the
// BODY frame (X forward, Y right, Z down - see config.h).
struct ImuSample {
  float gyro[3];    // deg/s  [roll rate, pitch rate, yaw rate]
  float accel[3];   // g      level & still reads about (0, 0, -1)
  float tempC;      // chip temperature
  uint32_t tUs;     // micros() when the data-ready interrupt fired
  float dt;         // seconds since the previous sample (~0.001)
};

struct ImuStats {
  uint32_t samples;      // good samples delivered
  uint32_t missed;       // data-ready pulses we were too slow to read
  uint32_t timeouts;     // no pulse at all within IMU_TIMEOUT_MS
  uint32_t busErrors;    // SPI returned all 0x00 / 0xFF (wiring / power fault)
  uint32_t dtMinUs, dtMaxUs;   // spacing between samples
  uint32_t readUsMax;    // longest SPI burst read
  uint32_t modeSwitches; // INT <-> POLL changes
  uint32_t spurious;     // INT pulses with no new data (noise on the pin)
};

enum class GyroCal : uint8_t { NotDone, Running, Done };
enum class AccCapture : uint8_t { Idle, Running, Done, Moved };

namespace Imu {
  // Call once from setup(). Resets + configures the chip, checks WHO_AM_I.
  // Returns false (and prints why) on any problem.
  bool begin();

  // Call once from the task that will consume samples. Starts the 2 kHz
  // poll timer and attaches the INT interrupt; both wake exactly this task.
  // Works with or without the INT pin connected.
  void start();

  // Block until the next sample (or timeout). Only call from the task
  // that called start(). Returns false on timeout or bus error.
  bool read(ImuSample &out, uint32_t timeoutMs = IMU_TIMEOUT_MS);

  // Gyro bias calibration. Runs inside read() over GYRO_CAL_SAMPLES
  // samples, restarting automatically if the quad is moved.
  void    requestGyroCal();       // safe to call from any task
  GyroCal gyroCalState();
  uint8_t gyroCalRetries();       // how many times it was disturbed
  float   gyroCalLastP2P();       // deg/s wobble seen in the last attempt
  void    gyroBias(float outDps[3]);  // in body frame, for display

  // Orientation / filter settings changed (in g_set): apply them on the
  // next read(). configGen() increments once they are applied.
  void     applySettings();
  uint32_t configGen();

  // Gyro bias in SENSOR axes, raw LSB. Valid = calibrated this boot or
  // loaded from flash. Gen bumps on each successful calibration.
  bool     gyroBiasValid();
  uint32_t gyroBiasGen();
  void     getGyroBiasRaw(float b[3]);
  void     setGyroBiasRaw(const float b[3]);   // before start() only

  // Accel calibration, SENSOR axes: a_g = (raw_g - off) * scale
  void     setAccelCal(const float off[3], const float scale[3]);  // any task
  void     getAccelCal(float off[3], float scale[3]);

  // Accel capture for the 6-position calibration: average 0.5 s of
  // UNcalibrated accel (sensor axes, g) while checking for motion.
  void       requestAccelCapture();
  AccCapture accelCaptureState();
  void       accelCaptureResult(float g[3]);
  void       sensorVecToBody(const float in[3], float out[3]);

  uint8_t  whoAmI();

  uint16_t chipId();      // bus<<8 | WHO_AM_I (calibration belongs to one chip)

  const char *chipName(); // e.g. "MPU6050 (I2C)"
  bool     healthy();             // false after several failures in a row
  ImuStats stats();
  bool     intMode();             // true = INT pin drives timing, false = polling
  uint32_t intRateHz();           // measured INT pulse rate (0 = not connected)
  void     resetStats();          // safe to call from any task
}
