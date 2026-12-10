#pragma once
// =====================================================================
//  filters.h  -  gyro filtering for the PID (not used by the attitude
//  estimator, which averages vibration out on its own)
//
//  Dynamic notch: motor/prop imbalance shakes the frame at the motors'
//  rotation rate (~80-100 Hz in a hover on an F330). A low-pass strong
//  enough to remove that would delay the whole control loop, so instead
//  we find the vibration peak with an FFT (core 0, ~30x a second) and cut
//  a narrow band around it on each axis (core 1, every sample).
//
//  Yaw low-pass: yaw only needs slow corrections, so it gets a plain PT1.
// =====================================================================
#include <Arduino.h>

struct Pt1 {
  float y = 0;
  float step(float x, float cutoffHz, float dt) {
    float rc = 1.0f / (2.0f * PI * cutoffHz);
    y += (x - y) * (dt / (rc + dt));
    return y;
  }
};

// Biquad notch (RBJ cookbook), transposed direct form II.
// Coefficients can change between samples without resetting the state.
struct Notch {
  float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
  float z1 = 0, z2 = 0;
  void set(float centerHz, float q, float sampleHz) {
    float w0 = 2.0f * PI * centerHz / sampleHz;
    float alpha = sinf(w0) / (2.0f * q);
    float c = cosf(w0);
    float a0 = 1.0f + alpha;
    b0 = 1.0f / a0;
    b1 = -2.0f * c / a0;
    b2 = 1.0f / a0;
    a1 = -2.0f * c / a0;
    a2 = (1.0f - alpha) / a0;
  }
  float step(float x) {
    float y = b0 * x + z1;
    z1 = b1 * x - a1 * y + z2;
    z2 = b2 * x - a2 * y;
    return y;
  }
};

// Peak finder, testable on its own: Hann-windowed DN_FFT-point FFT of x
// (sampled at fs), strongest bin between minHz and maxHz, refined by
// parabolic interpolation. Returns 0 if no clear peak (peak < 8x the
// band's average power).
constexpr int DN_FFT = 128;          // 128 ms window: catches a new vibration line ~25% sooner than 256 (tested on flight data)
constexpr int DN_MAX = 3;            // notches per axis (dn_count chooses 1..3)
float dnFindPeak(const float x[DN_FFT], float fs, float minHz, float maxHz);
// Up to maxPeaks separate peaks, ascending frequency. Returns how many.
int   dnFindPeaks(const float x[DN_FFT], float fs, float minHz, float maxHz, float out[], int maxPeaks);
// Notch-centre tracking (exposed for testing): see filters.cpp
void  dnTrack(float centre[], uint8_t age[], int n, const float peaks[], int found);

namespace GyroFilter {
  void begin();                        // starts the analysis task (core 0)
  // Flight task, every sample: raw gyro in, filtered gyro for the PID out.
  void apply(const float in[3], float out[3], float dt);
  float notchHz(int axis, int k = 0);  // notch k's centre (0 = unused)
  void  reset();                       // clear filter state (on arming)
}
