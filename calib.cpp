#include "calib.h"
#include "imu.h"
#include <Preferences.h>

namespace {
const char *NVS_NS = "cal";
Preferences prefs;

bool  s_accOk = false;               // accel calibration in use
float s_savedBias[3];                // gyro bias as last saved (raw LSB)
bool  s_haveSavedBias = false;
uint32_t s_lastBiasGen = 0;
constexpr float BIAS_SAVE_DELTA = 3.0f;   // raw LSB (~0.2 deg/s): don't wear flash for noise

// session
bool     s_active = false;
bool     s_capturing = false;
uint8_t  s_mask = 0;
float    s_face[Calib::N_FACES][3];  // averaged raw accel per face (sensor axes, g)

const char *FACE_NAMES[Calib::N_FACES] = {
  "Level (top up)", "Upside down", "Nose up", "Nose down", "Right side down", "Left side down"
};

// Which side is the quad lying on? Use the body-frame reading: the axis
// that carries most of gravity tells us. Returns -1 if it's not flat.
int detectFace(const float sensorG[3]) {
  float b[3];
  Imu::sensorVecToBody(sensorG, b);
  int axis = 0;
  for (int i = 1; i < 3; i++) if (fabsf(b[i]) > fabsf(b[axis])) axis = i;
  float n = sqrtf(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
  if (n < 0.3f || fabsf(b[axis]) < 0.75f * n) return -1;  // more than ~40 deg off a side
  // Accel reads the push AGAINST gravity (level: Z = -1).
  switch (axis) {
    case 2:  return b[2] < 0 ? 0 : 1;    // Z: level / upside down
    case 0:  return b[0] > 0 ? 2 : 3;    // X: nose up / nose down
    default: return b[1] < 0 ? 4 : 5;    // Y: right side down / left side down
  }
}

// Solve the 6x6 linear system A x = b (Gaussian elimination, partial pivot)
bool solve6(float A[6][6], float b[6], float x[6]) {
  for (int c = 0; c < 6; c++) {
    int piv = c;
    for (int r = c + 1; r < 6; r++) if (fabsf(A[r][c]) > fabsf(A[piv][c])) piv = r;
    if (fabsf(A[piv][c]) < 1e-9f) return false;
    if (piv != c) {
      for (int k = 0; k < 6; k++) { float t = A[c][k]; A[c][k] = A[piv][k]; A[piv][k] = t; }
      float t = b[c]; b[c] = b[piv]; b[piv] = t;
    }
    for (int r = c + 1; r < 6; r++) {
      float f = A[r][c] / A[c][c];
      for (int k = c; k < 6; k++) A[r][k] -= f * A[c][k];
      b[r] -= f * b[c];
    }
  }
  for (int r = 5; r >= 0; r--) {
    float s = b[r];
    for (int k = r + 1; k < 6; k++) s -= A[r][k] * x[k];
    x[r] = s / A[r][r];
  }
  return true;
}

// Find offset o and scale s (per axis) so that |(x - o) * s| = 1 for all
// six faces: a "sphere fit". Gauss-Newton, started from the simple
// min/max estimate. Placement doesn't have to be perfect for this.
bool sphereFit(const float x[][3], int n, float o[3], float s[3]) {
  for (int i = 0; i < 3; i++) {
    float mn = x[0][i], mx = x[0][i];
    for (int k = 1; k < n; k++) { mn = fminf(mn, x[k][i]); mx = fmaxf(mx, x[k][i]); }
    o[i] = (mx + mn) * 0.5f;
    s[i] = (mx - mn) > 0.2f ? 2.0f / (mx - mn) : 1.0f;
  }
  for (int it = 0; it < 30; it++) {
    float JtJ[6][6] = {}, Jtr[6] = {}, step[6];
    for (int k = 0; k < n; k++) {
      float d[3], r = -1, J[6];
      for (int i = 0; i < 3; i++) { d[i] = x[k][i] - o[i]; r += d[i] * d[i] * s[i] * s[i]; }
      for (int i = 0; i < 3; i++) {
        J[i]     = -2 * d[i] * s[i] * s[i];   // d r / d offset_i
        J[i + 3] =  2 * d[i] * d[i] * s[i];   // d r / d scale_i
      }
      for (int a = 0; a < 6; a++) {
        Jtr[a] -= J[a] * r;
        for (int b = 0; b < 6; b++) JtJ[a][b] += J[a] * J[b];
      }
    }
    if (!solve6(JtJ, Jtr, step)) return false;
    float maxStep = 0;
    for (int i = 0; i < 3; i++) {
      o[i] += step[i];
      s[i] += step[i + 3];
      maxStep = fmaxf(maxStep, fmaxf(fabsf(step[i]), fabsf(step[i + 3])));
    }
    if (maxStep < 1e-6f) break;
  }
  return true;
}

void saveAccel(const float o[3], const float s[3], bool ok) {
  float v[6] = { o[0], o[1], o[2], s[0], s[1], s[2] };
  prefs.begin(NVS_NS, false);
  prefs.putBytes("acc", v, sizeof(v));
  prefs.putBool("acc_ok", ok);
  prefs.end();
}
} // namespace

const char *Calib::faceName(int f) { return (f >= 0 && f < N_FACES) ? FACE_NAMES[f] : "?"; }

void Calib::begin() {
  // Calibration belongs to one physical chip. If the IMU was swapped, the
  // stored bias / accel calibration would be wrong: drop them.
  prefs.begin(NVS_NS, false);
  uint16_t chip = Imu::chipId();
  uint16_t saved = prefs.getUShort("chip", 0);
  bool legacySpi = saved == 0 && (chip >> 8) == 1;   // saved before chip tracking = the SPI chip
  if (saved != chip && !legacySpi) {
    if (prefs.isKey("gyro") || prefs.isKey("acc_ok"))
      Serial.printf("Calibration: IMU changed (0x%04X -> 0x%04X), old calibration discarded\n", saved, chip);
    prefs.remove("gyro"); prefs.remove("acc"); prefs.remove("acc_ok");
  }
  if (saved != chip) prefs.putUShort("chip", chip);
  prefs.end();
  prefs.begin(NVS_NS, true);
  float g[3];
  if (prefs.getBytes("gyro", g, sizeof(g)) == sizeof(g)) {
    Imu::setGyroBiasRaw(g);
    memcpy(s_savedBias, g, sizeof(g));
    s_haveSavedBias = true;
  }
  float v[6];
  if (prefs.getBool("acc_ok", false) && prefs.getBytes("acc", v, sizeof(v)) == sizeof(v)) {
    Imu::setAccelCal(v, v + 3);
    s_accOk = true;
  }
  prefs.end();
  s_lastBiasGen = Imu::gyroBiasGen();
}

void Calib::poll() {
  // Save a freshly calibrated gyro bias, if it moved noticeably
  uint32_t gen = Imu::gyroBiasGen();
  if (gen == s_lastBiasGen) return;
  s_lastBiasGen = gen;
  float b[3];
  Imu::getGyroBiasRaw(b);
  bool changed = !s_haveSavedBias;
  for (int i = 0; i < 3; i++) changed |= fabsf(b[i] - s_savedBias[i]) > BIAS_SAVE_DELTA;
  if (!changed) return;
  prefs.begin(NVS_NS, false);
  prefs.putBytes("gyro", b, sizeof(b));
  prefs.end();
  memcpy(s_savedBias, b, sizeof(b));
  s_haveSavedBias = true;
}

void    Calib::accStart()   { s_active = true; s_capturing = false; s_mask = 0; }
void    Calib::accCancel()  { s_active = false; s_capturing = false; }
bool    Calib::accActive()  { return s_active; }
uint8_t Calib::accMask()    { return s_mask; }
bool    Calib::accCalibrated() { return s_accOk; }

bool Calib::accCapture() {
  if (!s_active || s_capturing) return false;
  s_capturing = true;
  Imu::requestAccelCapture();
  return true;
}

int Calib::accCapturePoll(int &face) {
  if (!s_capturing) return 0;
  AccCapture st = Imu::accelCaptureState();
  if (st == AccCapture::Running || st == AccCapture::Idle) return 0;
  s_capturing = false;
  if (st == AccCapture::Moved) return 2;
  float g[3];
  Imu::accelCaptureResult(g);
  face = detectFace(g);
  if (face < 0) return 3;
  memcpy(s_face[face], g, sizeof(g));    // re-capturing a face replaces it
  s_mask |= (1 << face);
  return 1;
}

bool Calib::accFinish(char *msg, size_t len, float &worstErr) {
  worstErr = 0;
  if (!s_active) { snprintf(msg, len, "no calibration in progress"); return false; }
  if (s_mask != 0x3F) { snprintf(msg, len, "capture all 6 sides first"); return false; }

  float o[3], s[3];
  if (!sphereFit(s_face, N_FACES, o, s)) { snprintf(msg, len, "fit failed (bad captures)"); return false; }

  // Check: every face must now read 1 g, and the numbers must be sane
  for (int k = 0; k < N_FACES; k++) {
    float m = 0;
    for (int i = 0; i < 3; i++) { float a = (s_face[k][i] - o[i]) * s[i]; m += a * a; }
    worstErr = fmaxf(worstErr, fabsf(sqrtf(m) - 1.0f));
  }
  for (int i = 0; i < 3; i++) {
    if (s[i] < 0.6f || s[i] > 1.6f || fabsf(o[i]) > 0.8f) {
      snprintf(msg, len, "result out of range (axis %d: offset %.2f g, scale %.2f)", i, o[i], s[i]);
      return false;
    }
  }
  if (worstErr > 0.02f) {
    snprintf(msg, len, "inconsistent captures (error %.3f g); redo the sides", worstErr);
    return false;
  }

  Imu::setAccelCal(o, s);
  saveAccel(o, s, true);
  s_accOk = true;
  s_active = false;
  return true;
}

void Calib::accClear() {
  float o[3] = {0, 0, 0}, s[3] = {1, 1, 1};
  Imu::setAccelCal(o, s);
  saveAccel(o, s, false);
  s_accOk = false;
}
