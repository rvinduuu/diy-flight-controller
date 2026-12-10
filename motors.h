#pragma once
// =====================================================================
//  motors.h  -  DShot300 output to 4 ESCs, using the RMT peripheral
//
//  DShot frame = 16 bits, sent MSB first:
//    [11-bit value][1 telemetry-request bit][4-bit CRC]
//    value 0      = motor stop (also keeps the ESC armed and happy)
//    value 1..47  = special commands (beep, spin direction, ...)
//    value 48..2047 = throttle 0..100 %
//  DShot300: 300 kbit/s -> each bit is 3.33 us long; a "1" is high for
//  2.5 us, a "0" is high for 1.25 us. The ESC reads the bits from the
//  high-time, so there's no calibration, unlike old PWM ESCs.
// =====================================================================
#include <Arduino.h>

namespace Motors {
  constexpr int N = 4;
  constexpr uint16_t DSHOT_STOP = 0;
  constexpr uint16_t DSHOT_MIN  = 48;     // 0 % throttle (spinning at the ESC's minimum)
  constexpr uint16_t DSHOT_MAX  = 2047;   // 100 %

  bool begin();                           // set up the 4 RMT channels
  // Send one frame to every motor. Values are raw DShot (0 = stop).
  // Call from the flight task every loop.
  void write(const uint16_t value[N]);
  // Helper: throttle 0..1 -> DShot 48..2047
  uint16_t fromThrottle(float t);
  void lastValues(uint16_t out[N]);       // for telemetry
}
