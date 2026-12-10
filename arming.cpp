#include "arming.h"
#include "params.h"
#include "calib.h"
#include "motors.h"
#include "control.h"

namespace {
volatile bool     s_armed = false;
volatile uint16_t s_blockers = AB_BOOT;
volatile DisarmReason s_lastDisarm = DisarmReason::None;
volatile uint32_t s_armCount = 0;
bool s_switchSeenOff = false;       // arm switch must be OFF (with link) before arming
bool s_switchWasOn = false;
bool s_motorsOk = false;
volatile bool s_disarmRequest = false;

// Failsafe grace + link statistics (flight task only, read by others)
uint32_t s_lostSinceMs = 0;          // 0 = link OK
volatile bool s_inFailsafe = false;
float    s_lastGoodThrottle = 0;
volatile uint32_t s_drops = 0, s_maxGapMs = 0, s_armedAtMs = 0, s_armedMs = 0;

// Motor test, written by the console task
portMUX_TYPE s_mtMux = portMUX_INITIALIZER_UNLOCKED;
uint16_t s_mtPermille[4] = {0, 0, 0, 0};
volatile uint32_t s_mtLastMs = 0;
volatile bool s_mtActive = false;
constexpr uint32_t MOTOR_TEST_TIMEOUT_MS = 1000;
constexpr float    MAX_ARM_ANGLE_DEG = 25.0f;
constexpr uint32_t BOOT_HOLDOFF_MS = 2000;

void disarm(DisarmReason why) {
  if (s_armed) s_lastDisarm = why;
  s_inFailsafe = false;
  s_lostSinceMs = 0;
  s_armed = false;
  s_switchSeenOff = false;          // must flip the switch off again before re-arming
}
} // namespace

void Arming::setMotorsOk(bool ok) { s_motorsOk = ok; }
void Arming::requestDisarm() { s_disarmRequest = true; s_mtActive = false; }
void Arming::failNow() { disarm(DisarmReason::ImuFault); s_mtActive = false; }

void Arming::update(const ImuSample &imu, float rollDeg, float pitchDeg, uint16_t out[4]) {
  RcState rc = Rc::state();
  uint16_t armUs = rc.ch[constrain(g_set.armChannel, 1, 16) - 1];
  // Hysteresis: ON above the threshold, OFF 100 us below it, so a
  // jittery switch near the threshold can't flicker arm/disarm.
  bool switchOn = s_switchWasOn ? armUs > (uint32_t)g_set.armThreshold - 100
                                : armUs > (uint32_t)g_set.armThreshold;
  // No link: the switch position is unknown. Disarmed: treat as OFF (can't
  // arm). Armed: keep the last known position; the failsafe below decides.
  if (!rc.linkUp) switchOn = s_armed ? s_switchWasOn : false;
  s_switchWasOn = switchOn;
  if (rc.linkUp && !switchOn) s_switchSeenOff = true;

  // ---- what would stop arming right now? ----
  uint16_t b = 0;
  if (!rc.linkUp)                                  b |= AB_NO_LINK;
  if (rc.throttle > 0.05f)                         b |= AB_THROTTLE;
  if (!s_switchSeenOff)                            b |= AB_SWITCH;
  if (!Imu::gyroBiasValid() || Imu::gyroCalState() == GyroCal::Running) b |= AB_GYRO_CAL;
  if (!Imu::healthy())                             b |= AB_IMU;
  if (!Calib::accCalibrated())                     b |= AB_ACC_CAL;
  if (fabsf(rollDeg) > MAX_ARM_ANGLE_DEG || fabsf(pitchDeg) > MAX_ARM_ANGLE_DEG) b |= AB_ANGLE;
  if (s_mtActive)                                  b |= AB_MOTOR_TEST;
  if (Calib::accActive() || Control::bbSaving())   b |= AB_CALIBRATING;
  if (millis() < BOOT_HOLDOFF_MS)                  b |= AB_BOOT;
  if (!s_motorsOk)                                 b |= AB_MOTORS;
  s_blockers = b;

  // ---- state machine ----
  if (s_disarmRequest) { s_disarmRequest = false; disarm(DisarmReason::Command); }
  if (s_armed) {
    s_armedMs = millis() - s_armedAtMs;
    if (rc.frameAgeMs > s_maxGapMs && rc.frameAgeMs < 600000) s_maxGapMs = rc.frameAgeMs;
    if (!rc.linkUp) {
      if (!s_lostSinceMs) { s_lostSinceMs = millis() | 1; s_drops = s_drops + 1; }
      if (millis() - s_lostSinceMs >= (uint32_t)(g_set.failsafeDelay * 1000)) {
        disarm(DisarmReason::Failsafe);
      } else {
        // Ride it out: sticks centred (angle mode = level), last throttle held.
        rc.roll = rc.pitch = rc.yaw = 0;
        rc.throttle = s_lastGoodThrottle;
      }
    } else {
      s_lostSinceMs = 0;
      s_lastGoodThrottle = rc.throttle;
    }
    s_inFailsafe = s_armed && s_lostSinceMs;
  }
  if (s_armed) {
    if (!Imu::healthy())     disarm(DisarmReason::ImuFault);
    else if (!switchOn)      disarm(DisarmReason::Switch);
    // Crash / flip: tilted past crash_angle for 250 ms -> cut the motors so
    // the props don't thrash against the ground.
    static uint32_t tiltSince = 0;
    if (g_set.crashAngle > 0 && (fabsf(rollDeg) > g_set.crashAngle || fabsf(pitchDeg) > g_set.crashAngle)) {
      if (!tiltSince) tiltSince = millis() | 1;
      else if (millis() - tiltSince > 250) { disarm(DisarmReason::Crash); tiltSince = 0; }
    } else tiltSince = 0;
  } else if (switchOn && b == 0) {
    Control::reset();               // start the PID from a clean slate
    s_drops = 0; s_maxGapMs = 0; s_armedAtMs = millis(); s_armedMs = 0;
    s_lostSinceMs = 0; s_lastGoodThrottle = rc.throttle;
    s_armed = true;
    s_armCount = s_armCount + 1;
    s_mtActive = false;
  }

  // ---- motor outputs ----
  if (s_armed) {
    // Angle mode: sticks -> angle loop -> rate PID -> mixer.
    // Mixer output 0..1 is spread over idle..100 % so the motors never stop in the air.
    float mix[4];
    Control::update(imu, rollDeg, pitchDeg, rc, mix);
    float idle = g_set.motorIdle / 100.0f;
    for (int m = 0; m < 4; m++) out[m] = Motors::fromThrottle(idle + (1.0f - idle) * mix[m]);
    return;
  }

  if (s_mtActive && millis() - s_mtLastMs > MOTOR_TEST_TIMEOUT_MS) s_mtActive = false;
  if (s_mtActive) {
    uint16_t pm[4];
    portENTER_CRITICAL(&s_mtMux);
    memcpy(pm, s_mtPermille, sizeof(pm));
    portEXIT_CRITICAL(&s_mtMux);
    float cap = g_set.motorTestMax / 100.0f;
    for (int m = 0; m < 4; m++)
      out[m] = pm[m] ? Motors::fromThrottle(cap * pm[m] / 1000.0f) : Motors::DSHOT_STOP;
    return;
  }

  for (int m = 0; m < 4; m++) out[m] = Motors::DSHOT_STOP;
}

bool         Arming::armed()      { return s_armed; }
bool         Arming::inFailsafe() { return s_inFailsafe; }
Arming::LinkStats Arming::linkStats() { return { s_drops, s_maxGapMs, s_armedMs }; }
uint16_t     Arming::blockers()   { return s_blockers; }
DisarmReason Arming::lastDisarm() { return s_lastDisarm; }
uint32_t     Arming::armCount()   { return s_armCount; }
bool         Arming::motorTestActive() { return s_mtActive; }

bool Arming::setMotorTest(const uint16_t pm[4]) {
  if (s_armed) return false;
  portENTER_CRITICAL(&s_mtMux);
  for (int m = 0; m < 4; m++) s_mtPermille[m] = pm[m] > 1000 ? 1000 : pm[m];
  portEXIT_CRITICAL(&s_mtMux);
  s_mtLastMs = millis();
  s_mtActive = true;
  return true;
}

void Arming::stopMotorTest() {
  s_mtActive = false;
  portENTER_CRITICAL(&s_mtMux);
  memset(s_mtPermille, 0, sizeof(s_mtPermille));
  portEXIT_CRITICAL(&s_mtMux);
}
