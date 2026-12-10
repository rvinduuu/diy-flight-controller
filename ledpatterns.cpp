#include "ledpatterns.h"
#include <math.h>

namespace {
const float TAU = 6.2831853f;

LedRgb col(uint32_t c) { return { ((c >> 16) & 255) / 255.0f, ((c >> 8) & 255) / 255.0f, (c & 255) / 255.0f }; }
LedRgb scale(LedRgb c, float k) { return { c.r * k, c.g * k, c.b * k }; }
LedRgb mix(LedRgb a, LedRgb b, float k) { return { a.r + (b.r - a.r) * k, a.g + (b.g - a.g) * k, a.b + (b.b - a.b) * k }; }
const LedRgb WHITE = { 1, 1, 1 }, BLACK = { 0, 0, 0 };

float phase(float t, float cycle) { float p = fmodf(t, cycle); return p < 0 ? p + cycle : p; }
bool  in(float p, float start, float len) { return p >= start && p < start + len; }
float clamp01(float x) { return x < 0 ? 0 : x > 1 ? 1 : x; }

// Smooth bump: 0 outside [start, start+len], sine hump inside
float bump(float p, float start, float len) { return in(p, start, len) ? sinf(3.14159265f * (p - start) / len) : 0; }

LedRgb hsv(float h, float s, float v) {
  h = h - floorf(h);
  float i = floorf(h * 6), f = h * 6 - i;
  float p = v * (1 - s), q = v * (1 - f * s), t = v * (1 - (1 - f) * s);
  switch ((int)i % 6) {
    case 0: return { v, t, p }; case 1: return { q, v, p }; case 2: return { p, v, t };
    case 3: return { p, q, v }; case 4: return { t, p, v }; default: return { v, p, q };
  }
}

// Deterministic 0..1 noise per integer step (same formula in the JS preview)
float hash01(int n) { uint32_t x = (uint32_t)n * 2654435761u; x ^= x >> 13; x *= 1274126177u; x ^= x >> 16; return (x & 0xFFFF) / 65535.0f; }
} // namespace

LedRgb ledPattern(int mode, float t, uint32_t c1u, uint32_t c2u, float throttle, float tiltDeg) {
  LedRgb c1 = col(c1u), c2 = col(c2u);
  switch (mode) {
    case LP_STROBE: {
      float p = phase(t, 1000);
      return in(p, 0, 50) ? WHITE : BLACK;
    }
    case LP_AIRPLANE: {                       // anti-collision double strobe over a dim nav light
      float p = phase(t, 1200);
      if (in(p, 0, 50) || in(p, 150, 50)) return WHITE;
      return scale(c1, 0.25f);
    }
    case LP_HELI_BEACON: {                    // rotating beacon: a sharp sweep once per turn
      float p = phase(t, 1000);
      float k = cosf(TAU * p / 1000);
      k = k > 0 ? powf(k, 6) : 0;
      return scale(c1, k);
    }
    case LP_POLICE: {
      float p = phase(t, 1000);
      float q = fmodf(p, 500);
      bool on = q < 300 && fmodf(q, 100) < 50;
      return on ? (p < 500 ? c1 : c2) : BLACK;
    }
    case LP_BREATHE: {
      float p = phase(t, 3000);
      return scale(c1, 0.03f + 0.97f * (0.5f - 0.5f * cosf(TAU * p / 3000)));
    }
    case LP_SOLID:   return c1;
    case LP_RAINBOW: return hsv(phase(t, 4000) / 4000, 1, 1);
    case LP_HEARTBEAT: {
      float p = phase(t, 1200);
      return scale(c1, clamp01(bump(p, 0, 120) + 0.6f * bump(p, 250, 120)));
    }
    case LP_THROTTLE: {
      float th = clamp01(throttle);
      return hsv(0.33f * (1 - th), 1, 0.3f + 0.7f * th);   // green -> yellow -> red
    }
    case LP_TILT:    return mix(c1, c2, clamp01(tiltDeg / 30.0f));
    case LP_FIRE: {
      float s = t / 60.0f;
      int n = (int)floorf(s);
      float f = s - n;
      float k = hash01(n) + (hash01(n + 1) - hash01(n)) * f;
      return scale(c1, 0.45f + 0.55f * k);
    }
    case LP_BLINK2:  return phase(t, 1000) < 500 ? c1 : c2;
    case LP_BEACON:  return in(phase(t, 2000), 0, 80) ? c1 : BLACK;
    default:         return BLACK;               // LP_OFF
  }
}
