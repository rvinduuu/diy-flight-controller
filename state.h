#pragma once
// =====================================================================
//  state.h  -  a consistent copy of the flight task's latest data, for
//  slower tasks (console, telemetry). Implemented in FlightController.ino.
// =====================================================================
#include "imu.h"

struct FcSnapshot {
  ImuSample imu;
  float     q[4];        // attitude quaternion (w, x, y, z)
  bool      attReady;
};

FcSnapshot fcSnapshot();
uint32_t   fcLatencyMaxUs();
void       fcResetLatency();
