#pragma once
// =====================================================================
//  control.h  -  angle mode: angle loop -> rate PID -> quad-X mixer
//
//   sticks ──► target angle ──► ANGLE LOOP (P) ──► target rate ─┐
//   (roll, pitch)  (stick x ang_max)   (deg error x ang_p)        │
//   yaw stick ──────────────────────► target yaw rate ───────────┤
//                                                                 ▼
//   gyro ───────────────────────────────────────────►  RATE PID (P, I, D)
//                                                                 │ roll/pitch/yaw corrections
//   throttle stick ──────────────────────────────────►  MIXER  ◄──┘
//                                                         │
//                                              4 motor commands (0..1)
//
//  Signs (body frame, see config.h):
//    roll +  = right side down   pitch + = nose up   yaw + = nose right
//    stick forward = nose DOWN (negative pitch target)
// =====================================================================
#include "imu.h"
#include "rc.h"

struct ControlDebug {
  float targetRollDeg, targetPitchDeg;    // angle setpoints
  float rateSp[3];                        // deg/s setpoints into the rate PID
  float pid[3];                           // PID outputs (motor fraction)
  float throttle;                         // 0..1 after limits
  bool  groundIdle;                       // throttle stick at bottom: PID off
  float dPeak[3];                         // largest |D-term| since last debug() read
};

// Blackbox: while armed, the last BB_SAMPLES control steps (1 kHz) are
// kept in RAM; dump them after disarming ($bb) to analyse vibration.
constexpr int BB_SAMPLES = 4000;   // 4 s
constexpr int BB_FIELDS  = 14;     // gyro r,p,y | P r,p,y | D r,p,y | motors 1-4 | throttle
// Scaling: gyro x10 (0.1 deg/s), terms / motors / throttle x10000

namespace Control {
  // The recording is copied to flash (the unused "spiffs" partition) right
  // after disarming, so it survives the reset that opening the USB port
  // can cause, and power-off. Each arm starts a new recording.
  bool bbBegin();                  // allocate + find flash area (once at boot)
  void bbPoll(bool armed);         // from loop(): saves to flash after a disarm
  bool bbSaving();                 // true while writing flash (arming blocked)
  void bbSelfTest();               // fill with a test pattern + save (disarmed only)
  int  bbSavedCount();             // samples in the flash copy (0 = none)
  // Saved with the recording: why the last armed period ended + link stats.
  bool bbLastFlight(uint32_t &reason, uint32_t &drops, uint32_t &maxGapMs, uint32_t &armedMs);
  // Base64 of saved samples [first, first+n) in time order.
  // out must hold 4*ceil(n*BB_FIELDS*2/3)+1 chars. Returns length.
  int  bbChunk(int first, int n, char *out);
  void reset();   // clear integrators + filters (call when arming)
  // Flight task, while armed. out[] = motor commands 0..1 (M1..M4).
  void update(const ImuSample &imu, float rollDeg, float pitchDeg, const RcState &rc, float out[4]);
  ControlDebug debug();
}
