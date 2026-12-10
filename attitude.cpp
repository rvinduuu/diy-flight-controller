#include "attitude.h"
#include "params.h"

namespace {
float q0 = 1, q1 = 0, q2 = 0, q3 = 0;     // body -> earth quaternion
float eix = 0, eiy = 0, eiz = 0;          // integral of error (rad/s)
bool  s_init = false;
uint32_t s_initUs = 0;
volatile bool s_resetReq = false;
volatile bool s_yawResetReq = false;

constexpr float FAST_CONVERGE_S  = 1.5f;  // after init, trust accel strongly...
constexpr float FAST_CONVERGE_KP = 5.0f;  // ...so the estimate settles quickly
constexpr float ACC_MIN_G = 0.85f;        // only use accel when |a| is close to 1 g
constexpr float ACC_MAX_G = 1.15f;        //   (not during hard manoeuvres)
constexpr float EI_LIMIT  = 0.1f;         // rad/s, cap on learned bias

void fromEuler(float r, float p, float y) {
  float cr = cosf(r * 0.5f), sr = sinf(r * 0.5f);
  float cp = cosf(p * 0.5f), sp = sinf(p * 0.5f);
  float cy = cosf(y * 0.5f), sy = sinf(y * 0.5f);
  q0 = cr * cp * cy + sr * sp * sy;
  q1 = sr * cp * cy - cr * sp * sy;
  q2 = cr * sp * cy + sr * cp * sy;
  q3 = cr * cp * sy - sr * sp * cy;
}

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
} // namespace

void Attitude::reset()    { s_resetReq = true; }
void Attitude::resetYaw() { s_yawResetReq = true; }
bool Attitude::ready()    { return s_init; }

void Attitude::quaternion(float q[4]) { q[0] = q0; q[1] = q1; q[2] = q2; q[3] = q3; }

void Attitude::toEuler(const float q[4], float &r, float &p, float &y) {
  float w = q[0], x = q[1], yy = q[2], z = q[3];
  r = atan2f(2 * (w * x + yy * z), 1 - 2 * (x * x + yy * yy)) * RAD_TO_DEG;
  p = asinf(clampf(2 * (w * yy - z * x), -1, 1)) * RAD_TO_DEG;
  y = atan2f(2 * (w * z + x * yy), 1 - 2 * (yy * yy + z * z)) * RAD_TO_DEG;
}

void Attitude::update(const ImuSample &s) {
  if (s_resetReq) { s_resetReq = false; s_init = false; }

  // The accelerometer measures the push AGAINST gravity: level, it reads
  // Z = -1 g in our Z-down frame. Negate it to get the direction of
  // gravity ("down") as seen from the body.
  float ax = -s.accel[0], ay = -s.accel[1], az = -s.accel[2];
  float an = sqrtf(ax * ax + ay * ay + az * az);

  // ---- first sample: start from the accel's tilt, heading 0 ----
  if (!s_init) {
    if (an < 0.5f) return;                          // garbage, wait
    float roll  = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    fromEuler(roll, pitch, 0);
    eix = eiy = eiz = 0;
    s_init = true;
    s_initUs = s.tUs;
    return;
  }

  if (s_yawResetReq) {
    s_yawResetReq = false;
    float q[4] = { q0, q1, q2, q3 }, r, p, y;
    toEuler(q, r, p, y);
    fromEuler(r * DEG_TO_RAD, p * DEG_TO_RAD, 0);
  }

  float dt = clampf(s.dt, 0.0002f, 0.01f);
  float gx = s.gyro[0] * DEG_TO_RAD;
  float gy = s.gyro[1] * DEG_TO_RAD;
  float gz = s.gyro[2] * DEG_TO_RAD;

  float kp = g_set.attKp;
  if ((s.tUs - s_initUs) < (uint32_t)(FAST_CONVERGE_S * 1e6f) && kp < FAST_CONVERGE_KP)
    kp = FAST_CONVERGE_KP;

  // ---- correction from the accelerometer ----
  if (an > ACC_MIN_G && an < ACC_MAX_G) {
    ax /= an; ay /= an; az /= an;

    // Where the current estimate thinks "down" is, in body axes
    // (third row of the body->earth rotation matrix).
    float vx = 2 * (q1 * q3 - q0 * q2);
    float vy = 2 * (q0 * q1 + q2 * q3);
    float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

    // Error = measured down  x  estimated down. Its direction is the axis
    // to rotate about to line them up; its size grows with the mismatch.
    float ex = ay * vz - az * vy;
    float ey = az * vx - ax * vz;
    float ez = ax * vy - ay * vx;

    if (g_set.attKi > 0) {
      eix = clampf(eix + g_set.attKi * ex * dt, -EI_LIMIT, EI_LIMIT);
      eiy = clampf(eiy + g_set.attKi * ey * dt, -EI_LIMIT, EI_LIMIT);
      eiz = clampf(eiz + g_set.attKi * ez * dt, -EI_LIMIT, EI_LIMIT);
    } else {
      eix = eiy = eiz = 0;
    }
    gx += kp * ex + eix;
    gy += kp * ey + eiy;
    gz += kp * ez + eiz;
  }

  // ---- integrate: q_dot = 0.5 * q (x) (0, w) ----
  float h = 0.5f * dt;
  float a0 = q0, a1 = q1, a2 = q2;
  q0 += (-a1 * gx - a2 * gy - q3 * gz) * h;
  q1 += ( a0 * gx + a2 * gz - q3 * gy) * h;
  q2 += ( a0 * gy - a1 * gz + q3 * gx) * h;
  q3 += ( a0 * gz + a1 * gy - a2 * gx) * h;

  float n = 1.0f / sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
  q0 *= n; q1 *= n; q2 *= n; q3 *= n;
}
