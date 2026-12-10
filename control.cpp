#include "control.h"
#include "params.h"
#include "filters.h"
#include <esp_partition.h>
#include "arming.h"
#include "config.h"

namespace {

struct AxisPid {
  float integ = 0;        // integral of error (deg/s * s = deg)
  float lastGyro = 0;     // for the D term
  float dFilt = 0, dFilt2 = 0;   // two-stage low-passed derivative
  float pLast = 0, dLast = 0;     // last terms (blackbox)
  bool  haveLast = false;
};
AxisPid s_axis[3];

portMUX_TYPE s_dbgMux = portMUX_INITIALIZER_UNLOCKED;
ControlDebug s_dbg;
float s_dPeak[3];

int16_t *s_bb = nullptr;
volatile int s_bbHead = 0, s_bbCount = 0;   // next write slot, samples held
volatile bool s_bbDirty = false;             // recorded since last save
volatile bool s_bbSaving = false;
const esp_partition_t *s_bbPart = nullptr;
constexpr uint32_t BB_MAGIC = 0x32584242;    // "BBX2"
constexpr uint32_t BB_DATA_OFS = 4096;       // header in sector 0, data after
struct BbHeader { uint32_t magic, count, fields, hz, reason, drops, maxGapMs, armedMs; };

int16_t q16(float v, float scale) {
  float x = v * scale;
  return (int16_t)constrain(x, -32767.0f, 32767.0f);
}

// Quad-X mixer, Betaflight motor numbering (see config.h):
//                 roll  pitch  yaw
// M1 rear-right    -1    -1    -1     (CW prop)
// M2 front-right   -1    +1    +1     (CCW prop)
// M3 rear-left     +1    -1    +1     (CCW prop)
// M4 front-left    +1    +1    -1     (CW prop)
// roll +  (right side down) = left motors faster, right slower
// pitch + (nose up)         = front motors faster, rear slower
// yaw +   (nose right)      = CCW props faster: their drag twists the frame clockwise
const float MIX[4][3] = {
  { -1, -1, -1 },
  { -1, +1, +1 },
  { +1, -1, +1 },
  { +1, +1, -1 },
};

// PID gains are in friendly numbers; these scale them to motor fraction:
//   P: err [deg/s]            * P / 1000
//   I: integral [deg]         * I / 1000
//   D: d(gyro)/dt [deg/s^2]   * D / 1e6
float pidAxis(AxisPid &a, float sp, float gyro, float dt, float kp, float ki, float kd, bool runI) {
  float err = sp - gyro;

  // I: integrate, with anti-windup (I term limited to i_limit)
  float iLim = g_set.iLimit;
  if (runI && ki > 0) {
    a.integ += err * dt;
    float maxInteg = iLim * 1000.0f / ki;
    a.integ = constrain(a.integ, -maxInteg, maxInteg);
  }
  float iTerm = ki * a.integ / 1000.0f;

  // D on measurement (not error): a sudden stick move doesn't kick it.
  float dRaw = a.haveLast ? (gyro - a.lastGyro) / dt : 0;
  a.lastGyro = gyro;
  a.haveLast = true;
  // Two PT1 low-passes in series: the derivative amplifies fast motor
  // vibration, so it needs much more filtering than P does.
  float rc = 1.0f / (2.0f * PI * g_set.dtermLpfHz);
  float k = dt / (rc + dt);
  a.dFilt  += (dRaw    - a.dFilt)  * k;
  a.dFilt2 += (a.dFilt - a.dFilt2) * k;
  float dTerm = -kd * a.dFilt2 / 1e6f;

  float pTerm = kp * err / 1000.0f;
  a.pLast = pTerm;
  a.dLast = dTerm;
  float out = pTerm + iTerm + dTerm;
  return constrain(out, -g_set.pidLimit, g_set.pidLimit);
}
} // namespace

void Control::reset() {
  for (auto &a : s_axis) a = AxisPid();
  GyroFilter::reset();
  s_bbHead = 0;          // new arm = new recording
  s_bbCount = 0;
}

bool Control::bbBegin() {
  if (!s_bb) s_bb = (int16_t *)malloc(sizeof(int16_t) * BB_SAMPLES * BB_FIELDS);
  s_bbPart = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_SPIFFS, nullptr);
  if (s_bbPart && s_bbPart->size < BB_DATA_OFS + sizeof(int16_t) * BB_SAMPLES * BB_FIELDS) s_bbPart = nullptr;
  return s_bb != nullptr && s_bbPart != nullptr;
}

bool Control::bbSaving() { return s_bbSaving; }

void Control::bbSelfTest() {
  // Known pattern (no motors involved): sample i, field f = i*16 + f.
  if (!s_bb || Arming::armed()) return;
  for (int i = 0; i < BB_SAMPLES; i++)
    for (int f = 0; f < BB_FIELDS; f++) s_bb[i * BB_FIELDS + f] = (int16_t)(i * 16 + f);
  s_bbHead = 0; s_bbCount = BB_SAMPLES; s_bbDirty = true;
}

void Control::bbPoll(bool armed) {
  if (armed || !s_bbDirty || !s_bb || !s_bbPart) return;
  s_bbSaving = true;                       // blocks arming from here on
  if (Arming::armed()) { s_bbSaving = false; return; }   // armed in between: try later
  s_bbDirty = false;
  int count = s_bbCount, oldest = (s_bbHead - count + BB_SAMPLES) % BB_SAMPLES;
  size_t bytes = sizeof(int16_t) * BB_FIELDS * count;
  size_t eraseLen = (BB_DATA_OFS + bytes + 4095) & ~(size_t)4095;
  // Header is written last, so a half-finished save is never read as valid.
  if (esp_partition_erase_range(s_bbPart, 0, eraseLen) == ESP_OK) {
    bool ok = true;
    static int16_t stage[32 * BB_FIELDS];
    for (int i = 0; i < count && ok; i += 32) {
      int k = min(32, count - i);
      for (int j = 0; j < k; j++)
        memcpy(&stage[j * BB_FIELDS], &s_bb[((oldest + i + j) % BB_SAMPLES) * BB_FIELDS], sizeof(int16_t) * BB_FIELDS);
      ok = esp_partition_write(s_bbPart, BB_DATA_OFS + sizeof(int16_t) * BB_FIELDS * i, stage, sizeof(int16_t) * BB_FIELDS * k) == ESP_OK;
    }
    Arming::LinkStats ls = Arming::linkStats();
    BbHeader h = { BB_MAGIC, (uint32_t)count, BB_FIELDS, IMU_RATE_HZ,
                   (uint32_t)Arming::lastDisarm(), ls.drops, ls.maxGapMs, ls.armedMs };
    if (ok) esp_partition_write(s_bbPart, 0, &h, sizeof h);
  }
  s_bbSaving = false;
}

bool Control::bbLastFlight(uint32_t &reason, uint32_t &drops, uint32_t &maxGapMs, uint32_t &armedMs) {
  BbHeader h;
  if (!s_bbPart || esp_partition_read(s_bbPart, 0, &h, sizeof h) != ESP_OK || h.magic != BB_MAGIC) return false;
  reason = h.reason; drops = h.drops; maxGapMs = h.maxGapMs; armedMs = h.armedMs;
  return true;
}

int Control::bbSavedCount() {
  BbHeader h;
  if (!s_bbPart || esp_partition_read(s_bbPart, 0, &h, sizeof h) != ESP_OK) return 0;
  return (h.magic == BB_MAGIC && h.fields == BB_FIELDS && h.count <= BB_SAMPLES) ? (int)h.count : 0;
}

int Control::bbChunk(int first, int n, char *out) {
  static const char B64[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  static uint8_t raw[32 * BB_FIELDS * 2];
  if (n > 32 || first < 0 || first + n > bbSavedCount()) { out[0] = 0; return 0; }
  int nbytes = n * BB_FIELDS * 2;
  if (esp_partition_read(s_bbPart, BB_DATA_OFS + first * BB_FIELDS * 2, raw, nbytes) != ESP_OK) { out[0] = 0; return 0; }
  int len = 0;
  uint32_t acc = 0; int accBits = 0;
  for (int bi = 0; bi < nbytes; bi++) {
    acc = (acc << 8) | raw[bi]; accBits += 8;
    while (accBits >= 6) { accBits -= 6; out[len++] = B64[(acc >> accBits) & 63]; }
  }
  if (accBits) out[len++] = B64[(acc << (6 - accBits)) & 63];
  while (len % 4) out[len++] = '=';
  out[len] = 0;
  return len;
}

void Control::update(const ImuSample &s, float roll, float pitch, const RcState &rc, float out[4]) {
  ControlDebug d = {};
  float dt = s.dt;

  // ---- angle loop: stick -> target angle -> target rate ----
  d.targetRollDeg  =  rc.roll  * g_set.angleMax;
  d.targetPitchDeg = -rc.pitch * g_set.angleMax;     // stick forward = nose down
  d.rateSp[0] = constrain(g_set.angleP * (d.targetRollDeg  - roll),  -g_set.angleRateMax, g_set.angleRateMax);
  d.rateSp[1] = constrain(g_set.angleP * (d.targetPitchDeg - pitch), -g_set.angleRateMax, g_set.angleRateMax);
  d.rateSp[2] = rc.yaw * g_set.yawRate;

  // ---- throttle ----
  d.throttle = rc.throttle * g_set.throttleMax / 100.0f;
  // Throttle stick at the bottom = sitting on the ground: no PID (it
  // would fight the ground and wind up), motors at idle.
  d.groundIdle = rc.throttle < 0.05f;

  // ---- rate PID ----
  const float kp[3] = { g_set.pidRollP, g_set.pidPitchP, g_set.pidYawP };
  const float ki[3] = { g_set.pidRollI, g_set.pidPitchI, g_set.pidYawI };
  const float kd[3] = { g_set.pidRollD, g_set.pidPitchD, g_set.pidYawD };
  // Gyro for the PID: dynamic notch (motor vibration) + yaw low-pass
  float gyroF[3];
  GyroFilter::apply(s.gyro, gyroF, dt);
  for (int i = 0; i < 3; i++) {
    if (d.groundIdle) { s_axis[i].integ = 0; }
    float o = pidAxis(s_axis[i], d.rateSp[i], gyroF[i], dt, kp[i], ki[i], kd[i], !d.groundIdle);
    d.pid[i] = d.groundIdle ? 0 : o;
  }

  // ---- mixer ----
  float mix[4], mn = 1e9f, mx = -1e9f;
  for (int m = 0; m < 4; m++) {
    mix[m] = MIX[m][0] * d.pid[0] + MIX[m][1] * d.pid[1] + MIX[m][2] * d.pid[2];
    mn = fminf(mn, mix[m]);
    mx = fmaxf(mx, mix[m]);
  }
  // If the corrections alone need more than the full motor range, shrink
  // them (keeps the balance between axes, loses some strength).
  if (mx - mn > 1.0f) {
    float k = 1.0f / (mx - mn);
    for (int m = 0; m < 4; m++) mix[m] *= k;
    mn *= k; mx *= k;
  }
  // Move throttle so no motor goes below 0 or above 1: corrections win
  // over throttle, so the quad stays level even at full or low throttle.
  float thr = d.groundIdle ? 0 : constrain(d.throttle, -mn, 1.0f - mx);
  for (int m = 0; m < 4; m++) out[m] = constrain(thr + mix[m], 0.0f, 1.0f);

  // ---- blackbox ----
  if (s_bb) {
    int16_t *r = &s_bb[s_bbHead * BB_FIELDS];
    for (int i = 0; i < 3; i++) {
      r[i]     = q16(s.gyro[i], 10);
      r[3 + i] = q16(s_axis[i].pLast, 10000);
      r[6 + i] = q16(s_axis[i].dLast, 10000);
    }
    for (int m = 0; m < 4; m++) r[9 + m] = q16(out[m], 10000);
    r[13] = q16(d.throttle, 10000);
    s_bbHead = (s_bbHead + 1) % BB_SAMPLES;
    if (s_bbCount < BB_SAMPLES) s_bbCount = s_bbCount + 1;
    s_bbDirty = true;
  }

  portENTER_CRITICAL(&s_dbgMux);
  for (int i = 0; i < 3; i++) s_dPeak[i] = fmaxf(s_dPeak[i], fabsf(s_axis[i].dLast));
  s_dbg = d;
  portEXIT_CRITICAL(&s_dbgMux);
}

ControlDebug Control::debug() {
  ControlDebug d;
  portENTER_CRITICAL(&s_dbgMux);
  d = s_dbg;
  for (int i = 0; i < 3; i++) { d.dPeak[i] = s_dPeak[i]; s_dPeak[i] = 0; }
  portEXIT_CRITICAL(&s_dbgMux);
  return d;
}
