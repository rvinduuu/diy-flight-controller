// =====================================================================
//  imu.cpp  -  MPU6500 / MPU9250 (SPI) and MPU6050 (I2C) driver
//
//  begin() tries the SPI chip first, then an MPU6050 on I2C. The two have
//  the same register map for everything we use, except: the 6050 has no
//  separate accel filter register (CONFIG sets both), no SPI-only
//  USER_CTRL bit, and a different temperature formula.
//
//  Data flow, once per millisecond:
//    something wakes the flight task -> read() does one 16-byte SPI burst
//    (INT_STATUS + 14 data bytes) -> if INT_STATUS says "new data":
//    scale to deg/s and g -> subtract gyro bias -> rotate to body frame
//
//  What wakes the task (chosen automatically, switches at runtime):
//    INT mode : the IMU's INT pin pulses at 1 kHz -> ISR. Lowest latency,
//               exact sample timestamps.
//    POLL mode: a 2 kHz software timer. Used when INT is not wired or
//               stops. The INT_STATUS flag makes sure each sample is used
//               exactly once, even though the timer is not in sync with it.
//  The INT pin is only trusted after it has pulsed at a steady ~1 kHz for
//  1 second, so a floating/noisy pin cannot fool it.
// =====================================================================
#include "imu.h"
#include "params.h"
#include <SPI.h>
#include <Wire.h>
#include <esp_timer.h>

namespace {

// ---------------- MPU6500 register map (subset) ----------------
constexpr uint8_t REG_SMPLRT_DIV        = 0x19;
constexpr uint8_t REG_CONFIG            = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG       = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG      = 0x1C;
constexpr uint8_t REG_ACCEL_CONFIG2     = 0x1D;
constexpr uint8_t REG_INT_PIN_CFG       = 0x37;
constexpr uint8_t REG_INT_ENABLE        = 0x38;
constexpr uint8_t REG_INT_STATUS        = 0x3A;  // bit0 = new data ready (clears on read)
constexpr uint8_t REG_ACCEL_XOUT_H      = 0x3B;  // 14 data bytes start here
constexpr uint8_t REG_SIGNAL_PATH_RESET = 0x68;
constexpr uint8_t REG_USER_CTRL         = 0x6A;
constexpr uint8_t REG_PWR_MGMT_1        = 0x6B;
constexpr uint8_t REG_PWR_MGMT_2        = 0x6C;
constexpr uint8_t REG_WHO_AM_I          = 0x75;

constexpr uint8_t SPI_READ_BIT = 0x80;   // bit 7 of the register byte: 1 = read

// Full-scale ranges we configure, and the matching sensitivities
constexpr uint8_t GYRO_FS_2000DPS = 0x18;   // GYRO_CONFIG  FS_SEL=3, FCHOICE_B=00
constexpr uint8_t ACCEL_FS_8G     = 0x10;   // ACCEL_CONFIG AFS_SEL=2
constexpr float   GYRO_LSB_PER_DPS = 16.4f;
constexpr float   ACCEL_LSB_PER_G  = 4096.0f;

constexpr uint8_t FAIL_LIMIT = 10;  // consecutive failures before healthy()=false

constexpr uint32_t POLL_PERIOD_US   = 500;      // 2 kHz poll = 2x the sample rate
constexpr uint32_t SUPERVISE_US     = 250000;   // INT rate measured every 250 ms
constexpr uint8_t  INT_GOOD_WINDOWS = 4;        // 4 good windows (1 s) -> use INT

SPISettings spiSlow(IMU_SPI_WRITE_HZ, MSBFIRST, SPI_MODE3);
SPISettings spiFast(IMU_SPI_READ_HZ,  MSBFIRST, SPI_MODE3);

// ---------------- state ----------------
TaskHandle_t      s_task = nullptr;      // task the ISR / timer wakes
volatile uint32_t s_isrTimeUs = 0;       // timestamp written by the ISR
volatile uint32_t s_isrCount = 0;        // every INT edge, in either mode
volatile bool     s_intMode = false;     // true = INT pin drives the loop
esp_timer_handle_t s_pollTimer = nullptr;

uint32_t s_winStartUs = 0, s_winCount = 0;   // INT rate supervisor
uint8_t  s_goodWindows = 0;
uint32_t s_intRateHz = 0;

// Board orientation table. For each BODY axis {X fwd, Y right, Z down}:
// which SENSOR axis it equals (1=X 2=Y 3=Z), negative = reversed.
// Derived by hand, and every row is checked to be a proper rotation in begin().
const int8_t ORIENT_TABLE[8][3] = {
  {  1, -2, -3 },   // 0 chip up,   X to nose
  {  2,  1, -3 },   // 1 chip up,   X to right
  { -1,  2, -3 },   // 2 chip up,   X to tail
  { -2, -1, -3 },   // 3 chip up,   X to left
  {  1,  2,  3 },   // 4 chip down, X to nose
  { -2,  1,  3 },   // 5 chip down, X to right
  { -1, -2,  3 },   // 6 chip down, X to tail
  {  2, -1,  3 },   // 7 chip down, X to left
};
constexpr int N_ORIENT = sizeof(ORIENT_TABLE) / sizeof(ORIENT_TABLE[0]);

// DLPF register codes for each settings index
const uint8_t GYRO_DLPF_CODE[4]  = { 1, 2, 3, 4 };   // 184 / 92 / 41 / 20 Hz
const uint8_t ACCEL_DLPF_CODE[4] = { 2, 3, 4, 5 };   // 99 / 45 / 21 / 10 Hz

int8_t        s_map[3] = { 1, -2, -3 };   // active mapping (from the table)
volatile bool s_applyRequest = false;     // settings changed, apply in read()
volatile uint32_t s_configGen = 0;        // bumps each time settings are applied
uint8_t       s_whoAmI = 0;
enum class Bus : uint8_t { None, Spi, I2c };
Bus           s_bus = Bus::None;
uint8_t       s_i2cAddr = 0x68;

float    s_biasRaw[3] = {0, 0, 0};      // gyro bias, SENSOR frame, raw LSB
volatile bool     s_biasValid = false;   // a bias is known (calibrated or loaded from flash)
volatile uint32_t s_biasGen = 0;         // bumps on every successful gyro calibration

// Accel calibration, SENSOR frame:  a_g = (raw / LSB_PER_G - off) * scale
float s_accOff[3]   = {0, 0, 0};
float s_accScale[3] = {1, 1, 1};
float s_pendOff[3], s_pendScale[3];
volatile bool s_accCalPending = false;   // new values waiting to be applied in read()

// Accel capture (one side of the 6-position calibration): average raw
// accel while checking the gyro to make sure nothing moved.
constexpr uint32_t ACC_CAPTURE_SAMPLES = 500;   // 0.5 s
volatile AccCapture s_capState = AccCapture::Idle;
volatile bool       s_capRequest = false;
int32_t  s_capSum[3];
int16_t  s_capGMin[3], s_capGMax[3];
uint32_t s_capCount = 0;
float    s_capResult[3];
volatile GyroCal s_calState = GyroCal::NotDone;
volatile bool    s_calRequest = false;
volatile uint8_t s_calRetries = 0;
volatile float   s_calLastP2P = 0;       // wobble measured in the last attempt (deg/s)
int32_t  s_calSum[3];
int16_t  s_calMin[3], s_calMax[3];
uint32_t s_calCount = 0;

ImuStats      s_stats;
volatile bool s_statsResetRequest = false;
uint32_t      s_lastTUs = 0;
bool          s_haveLast = false;
uint8_t       s_failStreak = 0;

// ---------------- interrupt ----------------
// Keep the ISR tiny: timestamp + wake the task. All SPI work happens in
// the task, because SPI transactions are not safe inside an ISR.
// The ISR always counts edges (so the supervisor can measure the rate),
// but only wakes the task while in INT mode.
void IRAM_ATTR onDataReady() {
  s_isrTimeUs = micros();
  s_isrCount = s_isrCount + 1;
  if (!s_intMode || !s_task) return;
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(s_task, &woken);   // adds 1 to the task's counter
  if (woken) portYIELD_FROM_ISR();          // switch to it immediately
}

// Poll timer (runs in the esp_timer task, not an ISR)
void onPollTimer(void *) {
  if (!s_intMode && s_task) xTaskNotifyGive(s_task);
}

void setMode(bool useInt) {
  if (s_intMode == useInt) return;
  s_intMode = useInt;
  ulTaskNotifyTake(pdTRUE, 0);   // drop wake-ups from the old source
  s_haveLast = false;            // timing restarts
  s_goodWindows = 0;
  s_stats.modeSwitches++;
}

// Every 250 ms: how fast is the INT pin pulsing? Trust it only when it
// is steady at the expected rate; fall back to polling the moment it isn't.
void supervise() {
  uint32_t now = micros();
  uint32_t elapsed = now - s_winStartUs;
  if (elapsed < SUPERVISE_US) return;
  uint32_t cnt = s_isrCount;
  s_intRateHz = (uint32_t)((uint64_t)(cnt - s_winCount) * 1000000ULL / elapsed);
  s_winStartUs = now;
  s_winCount = cnt;

  bool good = s_intRateHz > IMU_RATE_HZ * 9 / 10 && s_intRateHz < IMU_RATE_HZ * 11 / 10;
  if (s_intMode) {
    if (!good) setMode(false);
  } else {
    s_goodWindows = good ? s_goodWindows + 1 : 0;
    if (s_goodWindows >= INT_GOOD_WINDOWS) setMode(true);
  }
}

// ---------------- low-level bus (SPI or I2C) ----------------
bool i2cRead(uint8_t reg, uint8_t *dst, size_t n) {
  Wire.beginTransmission(s_i2cAddr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(s_i2cAddr, (uint8_t)n) != n) return false;
  for (size_t i = 0; i < n; i++) dst[i] = Wire.read();
  return true;
}

void writeReg(uint8_t reg, uint8_t val) {
  if (s_bus == Bus::I2c) {
    Wire.beginTransmission(s_i2cAddr);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
    delayMicroseconds(50);
    return;
  }
  SPI.beginTransaction(spiSlow);
  digitalWrite(PIN_IMU_CS, LOW);
  SPI.transfer(reg & 0x7F);              // bit 7 = 0 -> write
  SPI.transfer(val);
  digitalWrite(PIN_IMU_CS, HIGH);
  SPI.endTransaction();
  delayMicroseconds(50);
}

uint8_t readReg(uint8_t reg) {
  if (s_bus == Bus::I2c) {
    uint8_t v = 0;
    return i2cRead(reg, &v, 1) ? v : 0;
  }
  SPI.beginTransaction(spiSlow);
  digitalWrite(PIN_IMU_CS, LOW);
  SPI.transfer(reg | SPI_READ_BIT);
  uint8_t v = SPI.transfer(0x00);
  digitalWrite(PIN_IMU_CS, HIGH);
  SPI.endTransaction();
  return v;
}

// Write, read back, complain if it did not stick.
bool writeVerify(uint8_t reg, uint8_t val, const char *name) {
  writeReg(reg, val);
  uint8_t got = readReg(reg);
  if (got != val) {
    Serial.printf("IMU: %s (0x%02X) wrote 0x%02X, read back 0x%02X\n", name, reg, val, got);
    return false;
  }
  return true;
}

inline int16_t be16(const uint8_t *p) { return (int16_t)((p[0] << 8) | p[1]); }

// ---------------- axis mapping ----------------
// A mapping is valid only if it is a proper rotation: each sensor axis used
// once, and determinant +1. A mirrored map (det -1) would flip ONE axis -
// e.g. roll correction pushing the wrong way - which is a guaranteed flip.
bool axisMapValid(const int8_t map[3]) {
  int idx[3];
  int signProduct = 1;
  for (int i = 0; i < 3; i++) {
    int m = map[i];
    if (m == 0 || m < -3 || m > 3) return false;
    idx[i] = abs(m) - 1;
    signProduct *= (m > 0) ? 1 : -1;
  }
  if (idx[0] == idx[1] || idx[0] == idx[2] || idx[1] == idx[2]) return false;
  int inversions = (idx[0] > idx[1]) + (idx[0] > idx[2]) + (idx[1] > idx[2]);
  int permSign = (inversions % 2) ? -1 : 1;
  return permSign * signProduct == 1;
}

inline void sensorToBody(const float in[3], float out[3]) {
  for (int i = 0; i < 3; i++) {
    int m = s_map[i];
    float v = in[abs(m) - 1];
    out[i] = (m > 0) ? v : -v;
  }
}

// ---------------- gyro calibration ----------------
// Average GYRO_CAL_SAMPLES raw readings. Track min/max per axis: if the
// spread is larger than noise, someone bumped the quad, so start over.
void calStep(const int16_t g[3]) {
  if (s_calCount == 0) {
    for (int i = 0; i < 3; i++) { s_calSum[i] = 0; s_calMin[i] = s_calMax[i] = g[i]; }
  }
  for (int i = 0; i < 3; i++) {
    s_calSum[i] += g[i];
    if (g[i] < s_calMin[i]) s_calMin[i] = g[i];
    if (g[i] > s_calMax[i]) s_calMax[i] = g[i];
  }
  if (++s_calCount < GYRO_CAL_SAMPLES) return;

  float worstP2P = 0;
  for (int i = 0; i < 3; i++) {
    float p2p = (s_calMax[i] - s_calMin[i]) / GYRO_LSB_PER_DPS;
    if (p2p > worstP2P) worstP2P = p2p;
  }
  s_calLastP2P = worstP2P;
  if (worstP2P <= g_set.gyroCalP2P) {
    for (int i = 0; i < 3; i++) s_biasRaw[i] = (float)s_calSum[i] / s_calCount;
    s_calState = GyroCal::Done;
    s_biasValid = true;
    s_biasGen = s_biasGen + 1;
  } else {
    s_calRetries = s_calRetries + 1;   // moved: try again
  }
  s_calCount = 0;
}

uint8_t gyroDlpf() { return GYRO_DLPF_CODE[constrain(g_set.gyroLpf, 0, 3)]; }
uint8_t accelDlpf() { return ACCEL_DLPF_CODE[constrain(g_set.accLpf, 0, 3)]; }

void loadOrientation() {
  int o = constrain(g_set.imuOrient, 0, N_ORIENT - 1);
  for (int i = 0; i < 3; i++) s_map[i] = ORIENT_TABLE[o][i];
}

// Called from inside read() (flight task) so SPI writes never collide
// with the burst read. The gyro bias is stored in SENSOR axes, so it
// stays valid when the orientation changes.
void applyPendingSettings() {
  s_applyRequest = false;
  loadOrientation();
  writeReg(REG_CONFIG, gyroDlpf());
  if (s_bus == Bus::Spi) writeReg(REG_ACCEL_CONFIG2, accelDlpf());   // 6050: CONFIG sets both
  s_configGen = s_configGen + 1;
}

void capStep(const int16_t a[3], const int16_t g[3]) {
  if (s_capCount == 0) {
    for (int i = 0; i < 3; i++) { s_capSum[i] = 0; s_capGMin[i] = s_capGMax[i] = g[i]; }
  }
  for (int i = 0; i < 3; i++) {
    s_capSum[i] += a[i];
    if (g[i] < s_capGMin[i]) s_capGMin[i] = g[i];
    if (g[i] > s_capGMax[i]) s_capGMax[i] = g[i];
  }
  if (++s_capCount < ACC_CAPTURE_SAMPLES) return;

  float worstP2P = 0;
  for (int i = 0; i < 3; i++) {
    float p2p = (s_capGMax[i] - s_capGMin[i]) / GYRO_LSB_PER_DPS;
    if (p2p > worstP2P) worstP2P = p2p;
  }
  if (worstP2P <= g_set.gyroCalP2P) {
    for (int i = 0; i < 3; i++) s_capResult[i] = (float)s_capSum[i] / s_capCount / ACCEL_LSB_PER_G;
    s_capState = AccCapture::Done;
  } else {
    s_capState = AccCapture::Moved;
  }
  s_capCount = 0;
}

void clearStats() {
  memset(&s_stats, 0, sizeof(s_stats));
  s_stats.dtMinUs = UINT32_MAX;
}

} // namespace

// =====================================================================
//  public API
// =====================================================================
bool Imu::begin() {
  clearStats();
  s_failStreak = FAIL_LIMIT;     // unhealthy until begin() succeeds

  for (int o = 0; o < N_ORIENT; o++) {
    if (!axisMapValid(ORIENT_TABLE[o])) {
      Serial.printf("IMU: orientation table row %d is not a valid rotation\n", o);
      return false;
    }
  }
  loadOrientation();

  pinMode(PIN_IMU_CS, OUTPUT);
  digitalWrite(PIN_IMU_CS, HIGH);
  pinMode(PIN_IMU_FSYNC, OUTPUT);
  digitalWrite(PIN_IMU_FSYNC, LOW);
  pinMode(PIN_IMU_INT, INPUT_PULLDOWN);   // unconnected pin reads a clean LOW

  // ---- 1. SPI: MPU6500 / MPU9250 ----
  Wire.end();                              // (a retry may have left I2C running on GPIO13)
  SPI.begin(PIN_IMU_SCK, PIN_IMU_MISO, PIN_IMU_MOSI, PIN_IMU_CS);
  s_bus = Bus::Spi;
  writeReg(REG_PWR_MGMT_1, 0x80);          // DEVICE_RESET
  delay(100);
  s_whoAmI = readReg(REG_WHO_AM_I);
  bool spiOk = s_whoAmI == 0x70 || s_whoAmI == 0x71 || s_whoAmI == 0x73;

  // ---- 2. I2C: MPU6050 (the 6500 family also works here) ----
  uint8_t spiWho = s_whoAmI;
  if (!spiOk) {
    SPI.end();
    s_bus = Bus::I2c;
    Wire.begin(PIN_IMU_I2C_SDA, PIN_IMU_I2C_SCL, IMU_I2C_HZ);
    bool found = false;
    for (uint8_t addr : { (uint8_t)0x68, (uint8_t)0x69 }) {
      s_i2cAddr = addr;
      uint8_t w = 0;
      if (i2cRead(REG_WHO_AM_I, &w, 1) && (w == 0x68 || w == 0x98 || w == 0x72 || w == 0x70 || w == 0x71 || w == 0x73)) {
        s_whoAmI = w;
        found = true;
        break;
      }
    }
    if (!found) {
      Wire.end();
      s_bus = Bus::None;
      // Only the boot attempts print: the 2 s background retries run in the
      // flight task and would cut into the configurator's JSON lines.
      static int s_reported = 0;
      if (s_reported < 3) { s_reported++; Serial.printf("IMU: none found (SPI WHO_AM_I = 0x%02X, nothing on I2C GPIO%d/%d)\n", spiWho, PIN_IMU_I2C_SDA, PIN_IMU_I2C_SCL); }
      return false;
    }
    writeReg(REG_PWR_MGMT_1, 0x80);        // DEVICE_RESET
    delay(100);
  }

  // Reset the digital filters/signal paths, wake up on the gyro clock
  writeReg(REG_SIGNAL_PATH_RESET, 0x07);   // gyro + accel + temp paths
  delay(100);
  if (s_bus == Bus::Spi) writeReg(REG_USER_CTRL, 0x10);   // I2C_IF_DIS: SPI only (must be redone after reset)
  writeReg(REG_PWR_MGMT_1, 0x01);          // clock = gyro PLL (more stable than internal RC)
  delay(10);

  bool ok = true;
  ok &= writeVerify(REG_PWR_MGMT_2,    0x00,                   "PWR_MGMT_2");     // all 6 axes on
  ok &= writeVerify(REG_CONFIG,        gyroDlpf(),             "CONFIG");         // gyro DLPF -> 1 kHz internal
  ok &= writeVerify(REG_SMPLRT_DIV,    1000 / IMU_RATE_HZ - 1, "SMPLRT_DIV");     // 1 kHz / (1+div)
  ok &= writeVerify(REG_GYRO_CONFIG,   GYRO_FS_2000DPS,        "GYRO_CONFIG");
  ok &= writeVerify(REG_ACCEL_CONFIG,  ACCEL_FS_8G,            "ACCEL_CONFIG");
  if (s_bus == Bus::Spi)
    ok &= writeVerify(REG_ACCEL_CONFIG2, accelDlpf(),          "ACCEL_CONFIG2");  // accel DLPF on (6050: CONFIG covers it)
  ok &= writeVerify(REG_INT_PIN_CFG,   0x00,                   "INT_PIN_CFG");    // active-high, push-pull, 50 us pulse
  ok &= writeVerify(REG_INT_ENABLE,    0x01,                   "INT_ENABLE");     // RAW_RDY_EN: data-ready interrupt
  if (!ok && s_bus == Bus::I2c) {          // marginal wiring: drop to the rated 400 kHz and check again
    Wire.setClock(IMU_I2C_SLOW_HZ);
    ok = readReg(REG_GYRO_CONFIG) == GYRO_FS_2000DPS && readReg(REG_INT_ENABLE) == 0x01;
    if (ok) Serial.println("IMU: I2C at 1 MHz unreliable, using 400 kHz");
  }
  if (ok) s_failStreak = 0;
  return ok;
}

void Imu::start() {
  s_task = xTaskGetCurrentTaskHandle();
  ulTaskNotifyTake(pdTRUE, 0);           // clear anything stale
  s_haveLast = false;
  s_intMode = false;                     // always start polling; supervisor
  s_winStartUs = micros();               // upgrades to INT if it proves itself
  s_winCount = s_isrCount;
  attachInterrupt(digitalPinToInterrupt(PIN_IMU_INT), onDataReady, RISING);

  esp_timer_create_args_t args = {};
  args.callback = onPollTimer;
  args.name = "imu_poll";
  esp_timer_create(&args, &s_pollTimer);
  esp_timer_start_periodic(s_pollTimer, POLL_PERIOD_US);
}

bool Imu::read(ImuSample &out, uint32_t timeoutMs) {
  if (s_statsResetRequest) { clearStats(); s_haveLast = false; s_statsResetRequest = false; }
  if (s_applyRequest) applyPendingSettings();

  uint32_t deadline = millis() + timeoutMs;
  uint8_t buf[16];
  uint32_t tUs;

  // Wait for a wake-up, read, and repeat until the IMU reports new data.
  // In POLL mode roughly every other wake-up finds nothing new; that's normal.
  for (;;) {
    supervise();
    int32_t left = (int32_t)(deadline - millis());
    uint32_t pulses = (left > 0) ? ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(left)) : 0;
    if (pulses == 0) {
      s_stats.timeouts++;
      if (s_intMode) {
        setMode(false);                  // INT went quiet: poll from now on
      } else if (s_failStreak < 255) {
        s_failStreak++;                  // even polling got nothing: real fault
      }
      s_haveLast = false;
      return false;
    }
    bool wasInt = s_intMode;

    // One burst: address + INT_STATUS + 14 data bytes
    // [status | ax ay az | temp | gx gy gz], data big-endian int16
    uint32_t r0 = micros();
    memset(buf, 0, sizeof(buf));
    bool busOk = true;
    if (s_bus == Bus::I2c) {
      busOk = i2cRead(REG_INT_STATUS, buf + 1, 15);   // same layout as the SPI burst
    } else {
      buf[0] = REG_INT_STATUS | SPI_READ_BIT;
      SPI.beginTransaction(spiFast);
      digitalWrite(PIN_IMU_CS, LOW);
      SPI.transfer(buf, sizeof(buf));    // full-duplex, in place
      digitalWrite(PIN_IMU_CS, HIGH);
      SPI.endTransaction();
    }
    uint32_t readUs = micros() - r0;
    if (readUs > s_stats.readUsMax) s_stats.readUsMax = readUs;

    // A dead bus returns all 0x00 (MISO stuck low) or all 0xFF (floating)
    bool all00 = true, allFF = true;
    for (int i = 2; i < 16; i++) { all00 &= (buf[i] == 0x00); allFF &= (buf[i] == 0xFF); }
    if (!busOk || all00 || allFF) {
      s_stats.busErrors++;
      if (s_failStreak < 255) s_failStreak++;
      return false;
    }

    if (!(buf[1] & 0x01)) {              // no new sample since last read
      if (wasInt) s_stats.spurious++;
      continue;
    }
    if (wasInt && pulses > 1) s_stats.missed += pulses - 1;
    tUs = wasInt ? s_isrTimeUs : r0;
    break;
  }
  s_failStreak = 0;
  const uint8_t *d = buf + 2;

  int16_t rawA[3] = { be16(d + 0), be16(d + 2),  be16(d + 4)  };
  int16_t rawT    =   be16(d + 6);
  int16_t rawG[3] = { be16(d + 8), be16(d + 10), be16(d + 12) };

  // Calibration runs on the same samples, inside this loop
  if (s_calRequest) {
    s_calRequest = false;
    s_calCount = 0;
    s_calRetries = 0;
    s_calState = GyroCal::Running;
  }
  if (s_calState == GyroCal::Running) calStep(rawG);

  if (s_capRequest) {
    s_capRequest = false;
    s_capCount = 0;
    s_capState = AccCapture::Running;
  }
  if (s_capState == AccCapture::Running) capStep(rawA, rawG);

  if (s_accCalPending) {
    for (int i = 0; i < 3; i++) { s_accOff[i] = s_pendOff[i]; s_accScale[i] = s_pendScale[i]; }
    s_accCalPending = false;
    s_configGen = s_configGen + 1;       // attitude restarts with the new accel
  }

  // Scale to physical units (still in the SENSOR frame)
  float g[3], a[3];
  for (int i = 0; i < 3; i++) {
    g[i] = (rawG[i] - s_biasRaw[i]) / GYRO_LSB_PER_DPS;
    a[i] = (rawA[i] / ACCEL_LSB_PER_G - s_accOff[i]) * s_accScale[i];
  }

  // Rotate into the BODY frame
  sensorToBody(g, out.gyro);
  sensorToBody(a, out.accel);
  out.tempC = s_bus == Bus::I2c && s_whoAmI == 0x68 ? rawT / 340.0f + 36.53f   // MPU6050
                                                     : rawT / 333.87f + 21.0f;   // MPU6500 family
  out.tUs = tUs;

  // INT mode: dt from the interrupt timestamps (= when the chip sampled).
  // POLL mode: our read time is up to 0.5 ms late (jittery), but we know
  // each new sample is exactly one IMU period after the last, so use that.
  if (s_haveLast) {
    uint32_t dtUs = tUs - s_lastTUs;
    out.dt = s_intMode ? dtUs * 1e-6f : 1.0f / IMU_RATE_HZ;
    if (dtUs < s_stats.dtMinUs) s_stats.dtMinUs = dtUs;
    if (dtUs > s_stats.dtMaxUs) s_stats.dtMaxUs = dtUs;
  } else {
    out.dt = 1.0f / IMU_RATE_HZ;
  }
  s_lastTUs = tUs;
  s_haveLast = true;

  s_stats.samples++;
  return true;
}

void    Imu::requestGyroCal() { s_calRequest = true; }
void    Imu::applySettings()  { s_applyRequest = true; }
uint32_t Imu::configGen()     { return s_configGen; }
GyroCal Imu::gyroCalState()   { return s_calState; }
uint8_t Imu::gyroCalRetries() { return s_calRetries; }
float   Imu::gyroCalLastP2P() { return s_calLastP2P; }
uint8_t Imu::whoAmI()         { return s_whoAmI; }
uint16_t Imu::chipId()        { return ((uint16_t)s_bus << 8) | s_whoAmI; }
const char *Imu::chipName() {
  if (s_bus == Bus::None) return "none";
  if (s_bus == Bus::I2c) return s_whoAmI == 0x68 ? "MPU6050 (I2C)" : "MPU6500-family (I2C)";
  return s_whoAmI == 0x71 || s_whoAmI == 0x73 ? "MPU9250 (SPI)" : "MPU6500 (SPI)";
}
bool    Imu::healthy()        { return s_failStreak < FAIL_LIMIT; }
ImuStats Imu::stats()         { return s_stats; }
bool     Imu::intMode()       { return s_intMode; }
bool     Imu::gyroBiasValid() { return s_biasValid; }
uint32_t Imu::gyroBiasGen()   { return s_biasGen; }

void Imu::getGyroBiasRaw(float b[3]) { for (int i = 0; i < 3; i++) b[i] = s_biasRaw[i]; }
void Imu::setGyroBiasRaw(const float b[3]) {
  for (int i = 0; i < 3; i++) s_biasRaw[i] = b[i];
  s_biasValid = true;
}

void Imu::setAccelCal(const float off[3], const float scale[3]) {
  for (int i = 0; i < 3; i++) { s_pendOff[i] = off[i]; s_pendScale[i] = scale[i]; }
  s_accCalPending = true;
}
void Imu::getAccelCal(float off[3], float scale[3]) {
  for (int i = 0; i < 3; i++) { off[i] = s_accOff[i]; scale[i] = s_accScale[i]; }
}

void       Imu::requestAccelCapture() { s_capState = AccCapture::Running; s_capRequest = true; }
AccCapture Imu::accelCaptureState()   { return s_capState; }
void       Imu::accelCaptureResult(float g[3]) { for (int i = 0; i < 3; i++) g[i] = s_capResult[i]; }
void       Imu::sensorVecToBody(const float in[3], float out[3]) { sensorToBody(in, out); }
uint32_t Imu::intRateHz()     { return s_intRateHz; }
void    Imu::resetStats()     { s_statsResetRequest = true; }

void Imu::gyroBias(float outDps[3]) {
  float b[3];
  for (int i = 0; i < 3; i++) b[i] = s_biasRaw[i] / GYRO_LSB_PER_DPS;
  sensorToBody(b, outDps);
}
