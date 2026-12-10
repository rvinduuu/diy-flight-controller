#pragma once
// =====================================================================
//  ledpatterns.h  -  the in-flight (armed) light patterns
//
//  Pure maths, no hardware: led.cpp calls it every 10 ms, and the
//  configurator's Lighting tab has a line-by-line JavaScript copy for the
//  live preview. KEEP THE TWO IN SYNC (same order, same timings).
// =====================================================================
#include <stdint.h>

struct LedRgb { float r, g, b; };   // 0..1

enum LedPattern : int32_t {
  LP_STROBE = 0,      // white flash once a second
  LP_AIRPLANE,        // dim nav colour + white double strobe (anti-collision)
  LP_HELI_BEACON,     // rotating-beacon sweep in colour 1
  LP_POLICE,          // triple flashes, colour 1 then colour 2
  LP_BREATHE,         // slow fade in/out, colour 1
  LP_SOLID,           // steady colour 1
  LP_RAINBOW,         // hue cycle
  LP_HEARTBEAT,       // double pulse, colour 1
  LP_THROTTLE,        // green -> yellow -> red with throttle
  LP_TILT,            // colour 1 when level, blends to colour 2 at 30 deg tilt
  LP_FIRE,            // flickering colour 1
  LP_BLINK2,          // alternate colour 1 / colour 2
  LP_BEACON,          // short colour-1 flash every 2 s
  LP_OFF,             // stealth
  LP_COUNT
};

#define LED_PATTERN_NAMES "Strobe (white flash)|Airplane (nav light + double strobe)|Helicopter beacon (rotating sweep)|" \
  "Police (colour 1 / colour 2 flashes)|Breathing|Solid colour|Rainbow|Heartbeat|Throttle colour (green to red)|" \
  "Tilt warning (colour 1 to colour 2)|Fire flicker|Two-colour blink|Beacon (single flash)|Off (stealth)"

// tMs: time in ms already scaled by the speed setting.
// throttle 0..1, tiltDeg = max(|roll|, |pitch|).  Brightness is applied by the caller.
LedRgb ledPattern(int mode, float tMs, uint32_t c1, uint32_t c2, float throttle, float tiltDeg);
