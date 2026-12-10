#include "led.h"
#include "params.h"
#include "arming.h"
#include "config.h"
#include "ledpatterns.h"
#include "rc.h"
#include "state.h"
#include "attitude.h"
#include <soc/gpio_reg.h>
#include <esp_cpu.h>

namespace {
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
int s_pin = -1;
volatile uint32_t s_previewUntil = 0;     // millis(): show the armed pattern while disarmed

// One WS2812 frame (GRB, MSB first). 0: 0.35 us high, 0.9 us low; 1: 0.8 / 0.45.
void IRAM_ATTR sendGRB(uint8_t r, uint8_t g, uint8_t b) {
  if (s_pin < 0) return;
  const uint32_t f = 240;                          // CPU MHz -> cycles per us
  const uint32_t T0H = f * 35 / 100, T1H = f * 80 / 100, TBIT = f * 125 / 100;
  uint32_t bits = ((uint32_t)g << 16) | ((uint32_t)r << 8) | b;
  volatile uint32_t *setReg, *clrReg;
  uint32_t mask;
  if (s_pin >= 32) { setReg = (volatile uint32_t *)GPIO_OUT1_W1TS_REG; clrReg = (volatile uint32_t *)GPIO_OUT1_W1TC_REG; mask = 1u << (s_pin - 32); }
  else             { setReg = (volatile uint32_t *)GPIO_OUT_W1TS_REG;  clrReg = (volatile uint32_t *)GPIO_OUT_W1TC_REG;  mask = 1u << s_pin; }
  portENTER_CRITICAL(&s_mux);                      // ~30 us, core 0 only
  for (int i = 23; i >= 0; i--) {
    uint32_t start = esp_cpu_get_cycle_count();
    uint32_t high = (bits >> i) & 1 ? T1H : T0H;
    *setReg = mask;
    while (esp_cpu_get_cycle_count() - start < high) {}
    *clrReg = mask;
    while (esp_cpu_get_cycle_count() - start < TBIT) {}
  }
  portEXIT_CRITICAL(&s_mux);
}

void ledTask(void *) {
  uint32_t t0 = millis();
  for (;;) {
    int want = g_set.ledPin == 0 ? 48 : g_set.ledPin == 1 ? 38 : -1;
    if (want != s_pin) {                           // pin changed in the configurator
      if (s_pin >= 0) { sendGRB(0, 0, 0); pinMode(s_pin, INPUT); }
      s_pin = want;
      if (s_pin >= 0) { pinMode(s_pin, OUTPUT); digitalWrite(s_pin, LOW); delay(1); }
    }
    uint32_t t = millis() - t0;
    bool fast = (t / 125) & 1;                     // 4 Hz blink
    bool slow = (t / 500) & 1;                     // 1 Hz blink
    const uint8_t L = 40;                          // brightness (WS2812 at 255 is blinding)
    uint8_t r = 0, g = 0, b = 0;
    auto set = [&](uint8_t R, uint8_t G, uint8_t B) { r = R; g = G; b = B; };
    uint16_t blk = Arming::blockers();

    // In-flight light: the pattern chosen in the Lighting tab
    auto flightLight = [&]() {
      float thr = 0, tilt = 0;
      if (g_set.ledMode == LP_THROTTLE) thr = Rc::state().throttle;
      if (g_set.ledMode == LP_TILT) {
        FcSnapshot s = fcSnapshot();
        float rr, pp, yy;
        Attitude::toEuler(s.q, rr, pp, yy);
        tilt = fmaxf(fabsf(rr), fabsf(pp));
      }
      LedRgb c = ledPattern(g_set.ledMode, t * g_set.ledSpeed / 100.0f, (uint32_t)g_set.ledColor1,
                            (uint32_t)g_set.ledColor2, thr, tilt);
      float k = 255.0f * g_set.ledBright / 100.0f;
      set((uint8_t)fminf(255, c.r * k), (uint8_t)fminf(255, c.g * k), (uint8_t)fminf(255, c.b * k));
    };
    bool preview = (int32_t)(s_previewUntil - millis()) > 0;

    DisarmReason why = Arming::lastDisarm();
    bool autoDisarm = why == DisarmReason::Failsafe || why == DisarmReason::ImuFault || why == DisarmReason::Crash;

    if (Arming::armed() && Arming::inFailsafe()) { fast ? set(L*3, L*3, L*3) : set(0, 0, L*2); }  // lost link, riding it out
    else if (Arming::armed() || preview) { flightLight(); }
    else if ((blk & AB_SWITCH) && autoDisarm && !(blk & AB_IMU)) {
      // Disarmed by itself with the switch still ON: orange + the reason colour
      if (fast) set(L, L/4, 0);
      else if (why == DisarmReason::Failsafe) set(0, 0, L);
      else if (why == DisarmReason::ImuFault) set(L, 0, 0);
      else set(L, 0, L);
    }
    else if (blk & AB_IMU)               { if (fast) set(L, 0, 0); }
    else if (blk & AB_MOTORS)            { fast ? set(L, 0, 0) : set(0, 0, L); }
    else if (blk & AB_CALIBRATING)       { if (fast) set(L, L*6/10, 0); }
    else if (blk & AB_GYRO_CAL)          { if (slow) set(L, L*6/10, 0); }
    else if (blk & AB_ACC_CAL)           { if (slow) set(L, 0, L); }
    else if (blk & AB_NO_LINK)           { if (slow) set(0, 0, L); }
    else if (blk & AB_SWITCH)            { if (fast) set(L, L/4, 0); }
    else if (blk & AB_THROTTLE)          { if (slow) set(L, L/4, 0); }
    else if (blk & AB_ANGLE)             { set(L, L/4, 0); }
    else if (blk & AB_MOTOR_TEST)        { set(0, L, L); }
    else if (blk & AB_BOOT)              { set(L/4, L/4, L/4); }
    else                                 { set(0, L, 0); }
    sendGRB(r, g, b);
    vTaskDelay(pdMS_TO_TICKS(10));                 // 100 Hz: crisp 50 ms strobe flashes
  }
}
} // namespace

void Led::preview(uint32_t seconds) {
  s_previewUntil = seconds ? millis() + seconds * 1000 : 0;
}

void Led::begin() {
  xTaskCreatePinnedToCore(ledTask, "led", 2048, nullptr, 1, nullptr, 0);
}
