// =====================================================================
//  FlightController.ino  -  ESP32-S3 quadcopter flight controller
//
//  Stage 2: IMU + attitude estimator + configurator link.
//
//  Core 1, high priority : flightTask  - woken by the IMU at 1 kHz
//  Core 1, priority 1    : loop()      - serial console / configurator
//
//  Modules:
//    config.h      pins and first-boot defaults
//    params.*      live settings table, saved in flash
//    imu.*         MPU6500/9250 SPI driver
//    attitude.*    Mahony filter -> quaternion
//    calib.*       gyro bias + accel 6-position calibration, saved in flash
//    rc.*          CRSF receiver input (UART, own task on core 0)
//    motors.*      DShot300 output (RMT), GPIO4-7
//    arming.*      arm/disarm, safety checks, failsafe, motor test
//    control.*     angle mode: angle loop -> rate PID -> quad-X mixer
//    console.*     Serial Monitor commands + configurator protocol
//    configurator/index.html   the web configurator (open in Chrome)
// =====================================================================
#include "config.h"
#include "params.h"
#include "imu.h"
#include "attitude.h"
#include "console.h"
#include "state.h"
#include "calib.h"
#include "rc.h"
#include "motors.h"
#include "arming.h"
#include "control.h"
#include "led.h"
#include "filters.h"

static portMUX_TYPE      g_snapMux = portMUX_INITIALIZER_UNLOCKED;
static FcSnapshot        g_snap;
static volatile uint32_t g_latencyUsMax = 0;   // IMU interrupt -> end of loop work
static TaskHandle_t      g_flightTask = nullptr;

FcSnapshot fcSnapshot() {
  FcSnapshot s;
  portENTER_CRITICAL(&g_snapMux);
  s = g_snap;
  portEXIT_CRITICAL(&g_snapMux);
  return s;
}
uint32_t fcLatencyMaxUs() { return g_latencyUsMax; }
void     fcResetLatency() { g_latencyUsMax = 0; }

// ---------------------------------------------------------------------
//  Flight task: everything that must run every IMU sample lives here.
// ---------------------------------------------------------------------
static bool g_imuOk = false;

static void flightTask(void *) {
  // No IMU (failed at boot, e.g. not powered yet or a loose wire): keep the
  // ESCs fed with DShot "stop" frames so they initialise and stay quiet,
  // and retry the IMU every 2 s. Arming stays blocked (IMU fault).
  const uint16_t stop[4] = {0, 0, 0, 0};
  uint32_t lastTry = millis();
  while (!g_imuOk) {
    // Run the arming logic with a blank sample so the configurator shows
    // the real blockers (IMU fault) and props-off motor test still works.
    // It can never arm here: Imu::healthy() is false until begin() succeeds.
    ImuSample blank = {};
    uint16_t dshot[4];
    Arming::update(blank, 0, 0, dshot);
    Motors::write(Arming::armed() ? stop : dshot);
    vTaskDelay(1);
    if (millis() - lastTry > 2000) {
      lastTry = millis();
      if (Imu::begin()) {
        Serial.printf("IMU found on retry, WHO_AM_I = 0x%02X\n", Imu::whoAmI());
        Calib::begin();
        g_imuOk = true;
      }
    }
  }
  Imu::start();
  // The gyro needs a moment to settle after the reset in Imu::begin():
  // measured on this board, the first second wobbles ~4 deg/s, later
  // ones ~1 deg/s. So start the boot calibration after 0.3 s.
  constexpr uint32_t CAL_SETTLE_SAMPLES = 300;
  uint32_t sampleCount = 0;

  bool     lastBiasValid = Imu::gyroBiasValid();
  uint32_t lastGen = Imu::configGen();
  ImuSample s;

  for (;;) {
    if (!Imu::read(s)) {
      // No IMU data: disarm and stop the motors (the ESCs also stop on
      // their own if they get no frames, but don't rely on that).
      Arming::failNow();
      const uint16_t stop[4] = {0, 0, 0, 0};
      Motors::write(stop);
      continue;
    }
    if (++sampleCount == CAL_SETTLE_SAMPLES) Imu::requestGyroCal();

    // Never integrate a gyro whose bias is unknown: this chip's roll bias
    // alone is ~10 deg/s, which would spin the estimate in circles.
    // Until a bias exists (calibrated, or loaded from flash), re-initialise
    // from the accelerometer every sample: correct tilt, no drift.
    bool biasValid = Imu::gyroBiasValid();
    uint32_t gen = Imu::configGen();
    if (!biasValid || !lastBiasValid || gen != lastGen) Attitude::reset();
    lastBiasValid = biasValid;
    lastGen = gen;

    Attitude::update(s);

    // ---- arming, angle mode (control.cpp) and motor output ----
    float q[4], rollDeg, pitchDeg, yawDeg;
    Attitude::quaternion(q);
    Attitude::toEuler(q, rollDeg, pitchDeg, yawDeg);
    rollDeg  -= g_set.trimRoll;       // level trim: board not perfectly flat on the frame
    pitchDeg -= g_set.trimPitch;
    uint16_t dshot[4];
    Arming::update(s, rollDeg, pitchDeg, dshot);
    Motors::write(dshot);

    FcSnapshot snap;
    snap.imu = s;
    Attitude::quaternion(snap.q);
    snap.attReady = Attitude::ready();
    portENTER_CRITICAL(&g_snapMux);
    g_snap = snap;
    portEXIT_CRITICAL(&g_snapMux);

    uint32_t latency = micros() - s.tUs;
    if (latency > g_latencyUsMax) g_latencyUsMax = latency;
  }
}

// ---------------------------------------------------------------------
void setup() {
  // Motor outputs first: hold the ESC signal lines LOW (no pulses = ESCs
  // stay disarmed) until the DShot driver exists.
  for (int pin : { PIN_MOTOR1, PIN_MOTOR2, PIN_MOTOR3, PIN_MOTOR4 }) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }

  Serial.begin(SERIAL_BAUD);
  delay(1500);
  Serial.println("\n=== ESP32-S3 DIY Flight Controller ===");

  memset(&g_snap, 0, sizeof(g_snap));
  g_snap.q[0] = 1;

  Params::begin();

  // On a cold battery power-up the IMU may still be starting: try a few times.
  for (int attempt = 0; attempt < 3 && !g_imuOk; attempt++) {
    if (attempt) delay(200);
    g_imuOk = Imu::begin();
  }
  if (g_imuOk) {
    Serial.printf("IMU OK: %s, WHO_AM_I = 0x%02X, orientation %ld\n", Imu::chipName(), Imu::whoAmI(), (long)g_set.imuOrient);
    Calib::begin();
    Serial.printf("Saved calibration: gyro bias %s, accel %s\n",
                  Imu::gyroBiasValid() ? "loaded" : "none yet", Calib::accCalibrated() ? "loaded" : "NOT calibrated");
  } else {
    Serial.println("IMU init FAILED - check IMU power/wiring. ESCs still get stop frames; retrying every 2 s.");
  }
  if (!Control::bbBegin()) Serial.println("Blackbox: no RAM or flash area (disabled)");
  bool motorsOk = Motors::begin();
  Arming::setMotorsOk(motorsOk);
  Serial.printf("Motors: DShot300 on GPIO%d/%d/%d/%d %s\n", PIN_MOTOR1, PIN_MOTOR2, PIN_MOTOR3, PIN_MOTOR4,
                motorsOk ? "OK" : "FAILED");
  // The flight task always runs: it feeds the ESCs even without an IMU.
  xTaskCreatePinnedToCore(flightTask, "flight", FLIGHT_TASK_STACK, nullptr,
                          FLIGHT_TASK_PRIORITY, &g_flightTask, FLIGHT_TASK_CORE);
  Led::begin();
  GyroFilter::begin();
  Rc::begin();
  Serial.printf("RC: searching for CRSF on GPIO%d / GPIO%d\n", PIN_RC_A, PIN_RC_B);
  Console::begin();
}

void loop() {
  Console::poll();
  Calib::poll();
  Control::bbPoll(Arming::armed());
  delay(1);
}
