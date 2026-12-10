#pragma once
// =====================================================================
//  led.h  -  status on the board's RGB LED (WS2812)
//
//  The LED needs precise ~1 us pulses, normally made by the RMT unit, but
//  DShot uses all 4 RMT transmit channels. So the bits are timed in
//  software by a low-priority task on core 0 (~30 us per update, 25 Hz);
//  the flight loop on core 1 is never touched.
//
//  Colour codes, highest priority first:
//    ARMED              the in-flight pattern chosen in the Lighting tab
//                       (default: white strobe)
//    ARMED, link lost   white / blue fast (failsafe delay: levelling, holding throttle)
//    Auto-disarmed, switch still ON: orange alternating with the reason:
//        blue = radio link lost   red = IMU fault   magenta = crash/flip
//    IMU fault          red, fast blink
//    Motor output fail  red / blue alternating
//    Calibrating        yellow, fast blink  (keep still)
//    Gyro not ready     yellow, slow blink
//    Accel not cal.     magenta, slow blink
//    No receiver link   blue, slow blink
//    Arm switch ON      orange, fast blink  (turn it off first)
//    Throttle not low   orange, slow blink
//    Too tilted         orange, solid
//    Motor test         cyan, solid
//    Booting            dim white
//    Ready to arm       green, solid
// =====================================================================
#include <stdint.h>
namespace Led {
  void begin();
  // Show the in-flight pattern for this long while disarmed (Lighting tab's
  // "Try on quad"); 0 stops. Real warnings still take priority.
  void preview(uint32_t seconds);
}
