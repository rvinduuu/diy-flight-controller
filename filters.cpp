#include "filters.h"
#include "params.h"
#include "config.h"

// ---------------------------------------------------------------------
//  FFT peak finder
// ---------------------------------------------------------------------
namespace {
void fft(float *re, float *im, int n) {         // in-place radix-2
  for (int i = 1, j = 0; i < n; i++) {
    int bit = n >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) { float t = re[i]; re[i] = re[j]; re[j] = t; t = im[i]; im[i] = im[j]; im[j] = t; }
  }
  for (int len = 2; len <= n; len <<= 1) {
    float ang = -2.0f * PI / len;
    float wr = cosf(ang), wi = sinf(ang);
    for (int i = 0; i < n; i += len) {
      float cr = 1, ci = 0;
      for (int k = 0; k < len / 2; k++) {
        int a = i + k, b = i + k + len / 2;
        float tr = re[b] * cr - im[b] * ci, ti = re[b] * ci + im[b] * cr;
        re[b] = re[a] - tr; im[b] = im[a] - ti;
        re[a] += tr;        im[a] += ti;
        float ncr = cr * wr - ci * wi; ci = cr * wi + ci * wr; cr = ncr;
      }
    }
  }
}
} // namespace

int dnFindPeaks(const float x[DN_FFT], float fs, float minHz, float maxHz, float out[], int maxPeaks) {
  static float re[DN_FFT], im[DN_FFT], pw[DN_FFT / 2];
  float mean = 0;
  for (int i = 0; i < DN_FFT; i++) mean += x[i];
  mean /= DN_FFT;
  for (int i = 0; i < DN_FFT; i++) {
    float w = 0.5f - 0.5f * cosf(2.0f * PI * i / (DN_FFT - 1));
    re[i] = (x[i] - mean) * w;
    im[i] = 0;
  }
  fft(re, im, DN_FFT);
  float binHz = fs / DN_FFT;
  int lo = max(2, (int)(minHz / binHz)), hi = min(DN_FFT / 2 - 2, (int)(maxHz / binHz) + 1);
  if (hi <= lo) return 0;
  float sum = 0;
  for (int k = lo; k <= hi; k++) { pw[k] = re[k] * re[k] + im[k] * im[k]; sum += pw[k]; }
  float avg = sum / (hi - lo + 1);

  // Strongest bins first; each found peak blocks +-3 bins (its own skirt)
  int found = 0, taken[8];
  for (int n = 0; n < maxPeaks && n < 8; n++) {
    int best = -1;
    for (int k = lo; k <= hi; k++) {
      bool blocked = false;
      for (int j = 0; j < found; j++) if (abs(k - taken[j]) <= 3) blocked = true;
      if (!blocked && (best < 0 || pw[k] > pw[best])) best = k;
    }
    if (best < 0 || !(pw[best] > 8.0f * avg) || pw[best] < 1e-6f) break;   // silence / just noise
    taken[found] = best;
    // Parabolic interpolation on the magnitudes around the peak
    float m0 = sqrtf(re[best-1]*re[best-1] + im[best-1]*im[best-1]);
    float m1 = sqrtf(pw[best]);
    float m2 = sqrtf(re[best+1]*re[best+1] + im[best+1]*im[best+1]);
    float den = m0 - 2 * m1 + m2;
    float shift = den != 0 ? 0.5f * (m0 - m2) / den : 0;
    out[found++] = (best + constrain(shift, -0.5f, 0.5f)) * binHz;
  }
  // ascending order: keeps each notch on "its" vibration line
  for (int i = 1; i < found; i++)
    for (int j = i; j > 0 && out[j] < out[j-1]; j--) { float t = out[j]; out[j] = out[j-1]; out[j-1] = t; }
  return found;
}

float dnFindPeak(const float x[DN_FFT], float fs, float minHz, float maxHz) {
  float f;
  return dnFindPeaks(x, fs, minHz, maxHz, &f, 1) ? f : 0;
}

// Track up to n notch centres from each analysis: every found peak moves
// the nearest centre (within 25 Hz) toward it, else takes a free slot.
// A centre not refreshed for ~2 s is dropped.
void dnTrack(float centre[], uint8_t age[], int n, const float peaks[], int found) {
  bool used[DN_MAX] = {false};
  for (int p = 0; p < found; p++) {
    int best = -1; float bestD = 25;
    for (int c = 0; c < n; c++)
      if (!used[c] && centre[c] > 0 && fabsf(centre[c] - peaks[p]) < bestD) { bestD = fabsf(centre[c] - peaks[p]); best = c; }
    if (best < 0) {                         // new line: free slot, else the stalest one
      for (int c = 0; c < n; c++) if (!used[c] && centre[c] == 0) { best = c; break; }
      if (best < 0) { int oldest = -1; for (int c = 0; c < n; c++) if (!used[c] && (oldest < 0 || age[c] > age[oldest])) oldest = c; best = oldest; }
      if (best < 0) continue;
      centre[best] = peaks[p];
    } else {
      centre[best] += 0.35f * (peaks[p] - centre[best]);   // smooth the jumps
    }
    used[best] = true;
    age[best] = 0;
  }
  for (int c = 0; c < n; c++)
    if (!used[c] && centre[c] > 0 && ++age[c] > 60) { centre[c] = 0; age[c] = 0; }
}

#ifndef HOST_TEST
// ---------------------------------------------------------------------
//  Runtime: ring buffer (flight task) -> analysis task -> notch centres
// ---------------------------------------------------------------------
namespace {
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
float s_ring[3][DN_FFT];
int   s_ringPos = 0;
volatile float s_center[3][DN_MAX];      // Hz, 0 = slot unused

Notch s_notch[3][DN_MAX];
uint8_t s_age[3][DN_MAX];
float s_notchSetHz[3][DN_MAX];
Pt1   s_yawLpf;

void analysisTask(void *) {
  static float buf[DN_FFT];
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(33));
    if (!g_set.dnEnable) { for (int a = 0; a < 3; a++) for (int c = 0; c < DN_MAX; c++) s_center[a][c] = 0; continue; }
    int n = constrain(g_set.dnCount, 1, DN_MAX);
    for (int a = 0; a < 3; a++) {
      portENTER_CRITICAL(&s_mux);
      int p = s_ringPos;
      for (int i = 0; i < DN_FFT; i++) buf[i] = s_ring[a][(p + i) % DN_FFT];   // oldest first
      portEXIT_CRITICAL(&s_mux);
      float peaks[DN_MAX];
      int found = dnFindPeaks(buf, IMU_RATE_HZ, g_set.dnMinHz, g_set.dnMaxHz, peaks, n);
      float c[DN_MAX];
      for (int k = 0; k < DN_MAX; k++) c[k] = k < n ? s_center[a][k] : 0;
      dnTrack(c, s_age[a], n, peaks, found);
      for (int k = 0; k < DN_MAX; k++) s_center[a][k] = c[k];
    }
  }
}
} // namespace

void GyroFilter::begin() {
  xTaskCreatePinnedToCore(analysisTask, "dnotch", 4096, nullptr, 2, nullptr, 0);
}

void GyroFilter::reset() {
  for (auto &ax : s_notch) for (auto &n : ax) { n.z1 = n.z2 = 0; }
  s_yawLpf.y = 0;
}

float GyroFilter::notchHz(int a, int k) { return g_set.dnEnable && k < DN_MAX ? s_center[a][k] : 0; }

void GyroFilter::apply(const float in[3], float out[3], float dt) {
  portENTER_CRITICAL(&s_mux);
  for (int a = 0; a < 3; a++) s_ring[a][s_ringPos] = in[a];
  s_ringPos = (s_ringPos + 1) % DN_FFT;
  portEXIT_CRITICAL(&s_mux);

  for (int a = 0; a < 3; a++) {
    float x = in[a];
    for (int k = 0; k < DN_MAX; k++) {
      float c = g_set.dnEnable ? s_center[a][k] : 0;
      if (c <= 0) continue;
      if (fabsf(c - s_notchSetHz[a][k]) > 0.5f) { s_notch[a][k].set(c, g_set.dnQ, IMU_RATE_HZ); s_notchSetHz[a][k] = c; }
      x = s_notch[a][k].step(x);
    }
    out[a] = x;
  }
  if (g_set.yawLpfHz > 0) out[2] = s_yawLpf.step(out[2], g_set.yawLpfHz, dt);
}
#endif
