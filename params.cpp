#include "params.h"
#include "ledpatterns.h"
#include "config.h"
#include "imu.h"
#include <Preferences.h>

Settings g_set;

static void imuChanged() { Imu::applySettings(); }

// ---------------------------------------------------------------------
//  THE parameter table. One row per setting.
//  key, label, group, tab, type, ptr, min, max, step, default, options,
//  row, col, help, onChange
// ---------------------------------------------------------------------
static const Param PARAMS[] = {
  { "imu_orient", "Board orientation", "IMU", "config", PType::Enum, &g_set.imuOrient,
    0, 7, 1, DEFAULT_IMU_ORIENT,
    "Chip up, X to nose|Chip up, X to right|Chip up, X to tail|Chip up, X to left|"
    "Chip down, X to nose|Chip down, X to right|Chip down, X to tail|Chip down, X to left",
    nullptr, nullptr,
    "How the IMU chip is mounted. 'Chip up' = component side facing the sky.", imuChanged },

  { "gyro_lpf", "Gyro low-pass (hardware)", "IMU", "config", PType::Enum, &g_set.gyroLpf,
    0, 3, 1, DEFAULT_GYRO_LPF,
    "184 Hz (2.9 ms delay)|92 Hz (3.9 ms delay)|41 Hz (5.9 ms delay)|20 Hz (9.9 ms delay)",
    nullptr, nullptr,
    "Lower = less vibration noise but more delay. 92 Hz is a safe start.", imuChanged },

  { "acc_lpf", "Accel low-pass (hardware)", "IMU", "config", PType::Enum, &g_set.accLpf,
    0, 3, 1, DEFAULT_ACC_LPF,
    "99 Hz|45 Hz|21 Hz|10 Hz",
    nullptr, nullptr,
    "Accel only slowly corrects the angle estimate, so heavy filtering is fine.", imuChanged },

  { "gyro_cal_p2p", "Gyro cal motion limit", "IMU", "config", PType::Float, &g_set.gyroCalP2P,
    0.5f, 20.0f, 0.5f, DEFAULT_GYRO_CAL_P2P,
    nullptr, nullptr, nullptr,
    "deg/s. If the gyro wobbles more than this during calibration, it restarts.", nullptr },

  { "att_kp", "Accel trust (Kp)", "Attitude estimator", "config", PType::Float, &g_set.attKp,
    0.0f, 5.0f, 0.05f, DEFAULT_ATT_KP,
    nullptr, nullptr, nullptr,
    "How hard the accel pulls the angle back to gravity. Higher = faster but more vibration sensitive.", nullptr },

  { "att_ki", "Gyro drift correction (Ki)", "Attitude estimator", "config", PType::Float, &g_set.attKi,
    0.0f, 0.5f, 0.005f, DEFAULT_ATT_KI,
    nullptr, nullptr, nullptr,
    "Slowly learns leftover gyro bias. 0 = off.", nullptr },

  { "rc_map", "Channel order", "Receiver", "rx", PType::Enum, &g_set.rcMap,
    0, 1, 1, DEFAULT_RC_MAP,
    "AETR (1 roll, 2 pitch, 3 throttle, 4 yaw)|TAER (1 throttle, 2 roll, 3 pitch, 4 yaw)",
    nullptr, nullptr,
    "Which channel is which stick. FlySky transmitters send AETR.", nullptr },

  { "rc_deadband", "Stick deadband", "Receiver", "rx", PType::Int, &g_set.rcDeadband,
    0, 50, 1, DEFAULT_RC_DEADBAND, nullptr, nullptr, nullptr,
    "Microseconds around centre that count as centred, so the quad doesn't creep.", nullptr },

  { "rc_timeout", "Signal-loss timeout", "Receiver", "rx", PType::Int, &g_set.rcTimeoutMs,
    50, 1000, 10, DEFAULT_RC_TIMEOUT_MS, nullptr, nullptr, nullptr,
    "Milliseconds without a valid frame before the link counts as lost (failsafe).", nullptr },

  { "rc_rev_roll", "Reverse roll", "Receiver", "rx", PType::Enum, &g_set.rcRevRoll,
    0, 1, 1, 0, "Normal|Reversed", nullptr, nullptr,
    "Use if the roll bar moves left when the stick goes right.", nullptr },
  { "rc_rev_pitch", "Reverse pitch", "Receiver", "rx", PType::Enum, &g_set.rcRevPitch,
    0, 1, 1, 0, "Normal|Reversed", nullptr, nullptr,
    "Pitch must read positive (bar to the right) when the stick is pushed forward.", nullptr },
  { "rc_rev_yaw", "Reverse yaw", "Receiver", "rx", PType::Enum, &g_set.rcRevYaw,
    0, 1, 1, 0, "Normal|Reversed", nullptr, nullptr,
    "Yaw bar must go right when the stick goes right.", nullptr },
  { "rc_rev_thr", "Reverse throttle", "Receiver", "rx", PType::Enum, &g_set.rcRevThrottle,
    0, 1, 1, 0, "Normal|Reversed", nullptr, nullptr,
    "Throttle must read 0% with the stick fully down.", nullptr },

  { "arm_ch", "Arm switch channel", "Arming", "rx", PType::Int, &g_set.armChannel,
    5, 16, 1, DEFAULT_ARM_CHANNEL, nullptr, nullptr, nullptr,
    "Channel number of the arm switch (5 = CH5).", nullptr },
  { "arm_us", "Arm above", "Arming", "rx", PType::Int, &g_set.armThreshold,
    1300, 1950, 10, DEFAULT_ARM_THRESHOLD, nullptr, nullptr, nullptr,
    "Microseconds. Arms above this, disarms 100 us below it. Set it between the switch's two positions.", nullptr },
  { "motor_idle", "Motor idle", "Motors", "config", PType::Float, &g_set.motorIdle,
    2.0f, 15.0f, 0.5f, DEFAULT_MOTOR_IDLE, nullptr, nullptr, nullptr,
    "% throttle the motors spin at when armed. Just enough for all 4 to spin smoothly.", nullptr },
  { "mt_max", "Motor test limit", "Motors", "config", PType::Float, &g_set.motorTestMax,
    5.0f, 30.0f, 1.0f, DEFAULT_MOTOR_TEST_MAX, nullptr, nullptr, nullptr,
    "% : the motor test sliders can't go above this. Props OFF for motor tests!", nullptr },

  { "pid_r_p", "Roll P", "Rate PID", "pid", PType::Float, &g_set.pidRollP,
    0, 10, 0.05, DEFAULT_PID_RP_P, nullptr, "Roll", "P",
    "Reacts to the rate error now. Too high = fast shaking.", nullptr },
  { "pid_r_i", "Roll I", "Rate PID", "pid", PType::Float, &g_set.pidRollI,
    0, 50, 0.5, DEFAULT_PID_RP_I, nullptr, "Roll", "I",
    "Removes slow, steady drift (wind, off-centre weight).", nullptr },
  { "pid_r_d", "Roll D", "Rate PID", "pid", PType::Float, &g_set.pidRollD,
    0, 300, 1, DEFAULT_PID_RP_D, nullptr, "Roll", "D",
    "Damps overshoot. Too high = hot motors, buzzing.", nullptr },
  { "pid_p_p", "Pitch P", "Rate PID", "pid", PType::Float, &g_set.pidPitchP,
    0, 10, 0.05, DEFAULT_PID_RP_P, nullptr, "Pitch", "P",
    "Reacts to the rate error now. Too high = fast shaking.", nullptr },
  { "pid_p_i", "Pitch I", "Rate PID", "pid", PType::Float, &g_set.pidPitchI,
    0, 50, 0.5, DEFAULT_PID_RP_I, nullptr, "Pitch", "I",
    "Removes slow, steady drift (wind, off-centre weight).", nullptr },
  { "pid_p_d", "Pitch D", "Rate PID", "pid", PType::Float, &g_set.pidPitchD,
    0, 300, 1, DEFAULT_PID_RP_D, nullptr, "Pitch", "D",
    "Damps overshoot. Too high = hot motors, buzzing.", nullptr },
  { "pid_y_p", "Yaw P", "Rate PID", "pid", PType::Float, &g_set.pidYawP,
    0, 10, 0.05, DEFAULT_PID_Y_P, nullptr, "Yaw", "P",
    "Reacts to the rate error now. Too high = fast shaking.", nullptr },
  { "pid_y_i", "Yaw I", "Rate PID", "pid", PType::Float, &g_set.pidYawI,
    0, 50, 0.5, DEFAULT_PID_Y_I, nullptr, "Yaw", "I",
    "Removes slow, steady drift (wind, off-centre weight).", nullptr },
  { "pid_y_d", "Yaw D", "Rate PID", "pid", PType::Float, &g_set.pidYawD,
    0, 300, 1, DEFAULT_PID_Y_D, nullptr, "Yaw", "D",
    "Damps overshoot. Too high = hot motors, buzzing.", nullptr },
  { "ang_p", "Self-level strength", "Angle mode", "pid", PType::Float, &g_set.angleP,
    0.5f, 15, 0.1f, DEFAULT_ANGLE_P, nullptr, nullptr, nullptr,
    "deg/s of correction per degree of tilt error. Higher = snappier levelling; too high = wobble.", nullptr },
  { "ang_max", "Max tilt", "Angle mode", "pid", PType::Float, &g_set.angleMax,
    10, 60, 1, DEFAULT_ANGLE_MAX, nullptr, nullptr, nullptr,
    "Degrees of tilt at full roll/pitch stick.", nullptr },
  { "ang_rate", "Max level rate", "Angle mode", "pid", PType::Float, &g_set.angleRateMax,
    50, 500, 10, DEFAULT_ANGLE_RATE, nullptr, nullptr, nullptr,
    "deg/s: the fastest the angle loop will rotate the quad.", nullptr },
  { "yaw_rate", "Yaw rate", "Angle mode", "pid", PType::Float, &g_set.yawRate,
    30, 500, 10, DEFAULT_YAW_RATE, nullptr, nullptr, nullptr,
    "deg/s at full yaw stick.", nullptr },
  { "thr_max", "Throttle limit", "Limits", "pid", PType::Float, &g_set.throttleMax,
    30, 100, 1, DEFAULT_THR_MAX, nullptr, nullptr, nullptr,
    "% : full throttle stick gives this much. Low for the first flights.", nullptr },
  { "pid_limit", "PID authority", "Limits", "pid", PType::Float, &g_set.pidLimit,
    0.05f, 0.5f, 0.01f, DEFAULT_PID_LIMIT, nullptr, nullptr, nullptr,
    "Max correction per axis, as a fraction of full motor range.", nullptr },
  { "i_limit", "I-term limit", "Limits", "pid", PType::Float, &g_set.iLimit,
    0.0f, 0.3f, 0.01f, DEFAULT_I_LIMIT, nullptr, nullptr, nullptr,
    "Max I-term, as a fraction of full motor range (anti wind-up).", nullptr },
  { "dterm_lpf", "D-term filter", "Limits", "pid", PType::Float, &g_set.dtermLpfHz,
    20, 200, 5, DEFAULT_DTERM_LPF, nullptr, nullptr, nullptr,
    "Hz (two-stage filter). Lower = less motor noise in D but more delay.", nullptr },
  { "led_pin", "LED pin", "LED hardware", "led", PType::Enum, &g_set.ledPin,
    0, 2, 1, 0, "GPIO48 (most S3 boards)|GPIO38 (DevKitC v1.1)|Off", nullptr, nullptr,
    "Board RGB LED that shows status / error colours. If it stays dark, try the other pin.", nullptr },
  { "fs_delay", "Failsafe delay", "Safety", "config", PType::Float, &g_set.failsafeDelay,
    0, 3, 0.1f, 1.0f, nullptr, nullptr, nullptr,
    "s. A radio dropout shorter than this doesn't disarm: the quad levels and holds its throttle until the link returns. Longer = disarm.", nullptr },
  { "led_mode", "In-flight pattern", "Lights", "led", PType::Enum, &g_set.ledMode,
    0, LP_COUNT - 1, 1, LP_STROBE, LED_PATTERN_NAMES, nullptr, nullptr,
    "What the LED does while armed. Warnings (link lost) still override it.", nullptr },
  { "led_c1", "Colour 1", "Lights", "led", PType::Color, &g_set.ledColor1,
    0, 16777215, 1, 0xFF0000, nullptr, nullptr, nullptr,
    "Main colour (nav light, beacon, breathing, solid...).", nullptr },
  { "led_c2", "Colour 2", "Lights", "led", PType::Color, &g_set.ledColor2,
    0, 16777215, 1, 0x0000FF, nullptr, nullptr, nullptr,
    "Second colour (police, two-colour blink, tilt warning).", nullptr },
  { "led_bright", "Brightness", "Lights", "led", PType::Float, &g_set.ledBright,
    5, 100, 5, 50, nullptr, nullptr, nullptr,
    "% of full. The board LED is very bright at 100.", nullptr },
  { "led_speed", "Speed", "Lights", "led", PType::Float, &g_set.ledSpeed,
    25, 400, 5, 100, nullptr, nullptr, nullptr,
    "% of normal pattern speed.", nullptr },
  { "crash_angle", "Crash disarm angle", "Safety", "config", PType::Float, &g_set.crashAngle,
    0, 90, 5, 60, nullptr, nullptr, nullptr,
    "deg. Armed and tilted past this for 0.25 s = motors cut (crash / flip). 0 = off.", nullptr },
  { "dn_on", "Dynamic notch", "Filters", "pid", PType::Enum, &g_set.dnEnable,
    0, 1, 1, 1, "Off|On", nullptr, nullptr,
    "Finds the motor/prop vibration frequency (FFT) and cuts a narrow band around it, per axis.", nullptr },
  { "dn_count", "Notches per axis", "Filters", "pid", PType::Int, &g_set.dnCount,
    1, 3, 1, 2, nullptr, nullptr, nullptr,
    "How many separate vibration lines to remove. Motors at different speeds make several (e.g. 88 + 118 Hz); one notch then hops between them.", nullptr },
  { "dn_min", "Notch search from", "Filters", "pid", PType::Float, &g_set.dnMinHz,
    40, 200, 5, 60, nullptr, nullptr, nullptr,
    "Hz. Lowest frequency the notch may sit at. Too low = it can cut real flying movement.", nullptr },
  { "dn_max", "Notch search to", "Filters", "pid", PType::Float, &g_set.dnMaxHz,
    150, 450, 10, 300, nullptr, nullptr, nullptr,
    "Hz. Highest frequency the notch searches.", nullptr },
  { "dn_q", "Notch width (Q)", "Filters", "pid", PType::Float, &g_set.dnQ,
    1, 8, 0.1f, 3, nullptr, nullptr, nullptr,
    "Higher = narrower notch (less delay, but must sit exactly on the peak). 3 is a good start.", nullptr },
  { "yaw_lpf", "Yaw low-pass", "Filters", "pid", PType::Float, &g_set.yawLpfHz,
    0, 150, 5, 40, nullptr, nullptr, nullptr,
    "Hz. Yaw only needs slow corrections, so its gyro is smoothed hard. 0 = off.", nullptr },
  { "trim_roll", "Level trim roll", "Level trim", "config", PType::Float, &g_set.trimRoll,
    -15, 15, 0.1f, 0, nullptr, nullptr, nullptr,
    "deg. Set with Calibration -> Set level, with the quad on a level floor.", nullptr },
  { "trim_pitch", "Level trim pitch", "Level trim", "config", PType::Float, &g_set.trimPitch,
    -15, 15, 0.1f, 0, nullptr, nullptr, nullptr,
    "deg. Set with Calibration -> Set level.", nullptr },

};

static constexpr int N_PARAMS = sizeof(PARAMS) / sizeof(PARAMS[0]);
static bool s_dirty = false;
static Preferences s_prefs;
static const char *NVS_NS = "fc";

static float rawGet(const Param &p) {
  return p.type == PType::Float ? *(float *)p.ptr : (float)*(int32_t *)p.ptr;
}

static void rawSet(const Param &p, float v) {
  if (v < p.min) v = p.min;
  if (v > p.max) v = p.max;
  if (p.type == PType::Float) *(float *)p.ptr = v;
  else                        *(int32_t *)p.ptr = (int32_t)lroundf(v);
}

void Params::begin() {
  s_prefs.begin(NVS_NS, true);               // read-only
  for (int i = 0; i < N_PARAMS; i++) {
    const Param &p = PARAMS[i];
    float v = p.def;
    if (s_prefs.isKey(p.key)) {
      v = (p.type == PType::Float) ? s_prefs.getFloat(p.key, p.def)
                                   : (float)s_prefs.getInt(p.key, (int32_t)p.def);
    }
    rawSet(p, v);                            // clamps anything out of range
  }
  s_prefs.end();
  s_dirty = false;
}

int          Params::count()       { return N_PARAMS; }
const Param &Params::at(int i)     { return PARAMS[i]; }
float        Params::get(const Param &p) { return rawGet(p); }
bool         Params::dirty()       { return s_dirty; }

const Param *Params::find(const char *key) {
  for (int i = 0; i < N_PARAMS; i++)
    if (strcmp(PARAMS[i].key, key) == 0) return &PARAMS[i];
  return nullptr;
}

float Params::set(const Param &p, float v) {
  float before = rawGet(p);
  rawSet(p, v);
  float after = rawGet(p);
  if (after != before) {
    s_dirty = true;
    if (p.onChange) p.onChange();
  }
  return after;
}

bool Params::save() {
  if (!s_prefs.begin(NVS_NS, false)) return false;
  bool ok = true;
  for (int i = 0; i < N_PARAMS; i++) {
    const Param &p = PARAMS[i];
    size_t n = (p.type == PType::Float) ? s_prefs.putFloat(p.key, *(float *)p.ptr)
                                        : s_prefs.putInt(p.key, *(int32_t *)p.ptr);
    ok &= (n > 0);
  }
  s_prefs.end();
  if (ok) s_dirty = false;
  return ok;
}

void Params::loadDefaults() {
  for (int i = 0; i < N_PARAMS; i++) {
    const Param &p = PARAMS[i];
    rawSet(p, p.def);
  }
  Imu::applySettings();
  s_dirty = true;
}
