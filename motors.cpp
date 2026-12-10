#include "motors.h"
#include "config.h"

namespace {
const int PINS[Motors::N] = { PIN_MOTOR1, PIN_MOTOR2, PIN_MOTOR3, PIN_MOTOR4 };

// RMT tick = 25 ns (40 MHz). DShot300 bit = 3.333 us = 133 ticks.
constexpr uint32_t RMT_HZ = 40000000;
constexpr uint16_t T1H = 100, T1L = 33;   // "1": 2.50 us high, 0.83 us low
constexpr uint16_t T0H = 50,  T0L = 83;   // "0": 1.25 us high, 2.08 us low

rmt_data_t s_frame[Motors::N][16];
volatile uint16_t s_last[Motors::N] = {0, 0, 0, 0};
bool s_ok = false;

uint16_t packet(uint16_t value) {
  uint16_t v = (value << 1);                          // telemetry bit = 0
  uint16_t crc = (v ^ (v >> 4) ^ (v >> 8)) & 0x0F;
  return (v << 4) | crc;
}
} // namespace

bool Motors::begin() {
  s_ok = true;
  for (int m = 0; m < N; m++) {
    s_ok &= rmtInit(PINS[m], RMT_TX_MODE, RMT_MEM_NUM_BLOCKS_1, RMT_HZ);
    s_ok &= rmtSetEOT(PINS[m], 0);                    // line idles LOW between frames
  }
  return s_ok;
}

uint16_t Motors::fromThrottle(float t) {
  t = constrain(t, 0.0f, 1.0f);
  return DSHOT_MIN + (uint16_t)lroundf(t * (DSHOT_MAX - DSHOT_MIN));
}

void Motors::write(const uint16_t value[N]) {
  if (!s_ok) return;
  for (int m = 0; m < N; m++) {
    uint16_t v = value[m] > DSHOT_MAX ? DSHOT_MAX : value[m];
    s_last[m] = v;
    uint16_t p = packet(v);
    for (int b = 0; b < 16; b++) {
      bool one = p & (0x8000 >> b);
      s_frame[m][b].level0 = 1;
      s_frame[m][b].duration0 = one ? T1H : T0H;
      s_frame[m][b].level1 = 0;
      s_frame[m][b].duration1 = one ? T1L : T0L;
    }
    // A frame takes 53 us; at 1 kHz the previous one is long finished.
    rmtWriteAsync(PINS[m], s_frame[m], 16);
  }
}

void Motors::lastValues(uint16_t out[N]) {
  for (int m = 0; m < N; m++) out[m] = s_last[m];
}
