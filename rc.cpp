#include "rc.h"
#include "config.h"
#include "params.h"

namespace {

constexpr uint8_t CRSF_TYPE_LINK_STATS = 0x14;
constexpr uint8_t CRSF_TYPE_RC_CHANNELS = 0x16;
constexpr uint8_t CRSF_MAX_LEN = 62;

HardwareSerial &uart = Serial1;

portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
RcState  s_state;                 // published copy (under s_mux)
uint32_t s_lastFrameMs = 0;
bool     s_everFrame = false;

// CRC-8 DVB-S2, polynomial 0xD5
uint8_t crc8(const uint8_t *p, size_t n) {
  uint8_t crc = 0;
  while (n--) {
    crc ^= *p++;
    for (int i = 0; i < 8; i++) crc = (crc & 0x80) ? (crc << 1) ^ 0xD5 : crc << 1;
  }
  return crc;
}

// CRSF channel value (172..1811, centre 992) -> microseconds (988..2012)
inline uint16_t crsfToUs(uint16_t v) { return (uint16_t)(1500 + ((int32_t)v - 992) * 5 / 8); }

// Stick: microseconds -> -1..+1 around 1500, with a deadband
float stick(uint16_t us, bool rev) {
  float d = (float)us - 1500.0f;
  float db = (float)g_set.rcDeadband;
  if (fabsf(d) <= db) d = 0;
  else d = (d > 0) ? d - db : d + db;
  float v = constrain(d / (500.0f - db), -1.0f, 1.0f);
  return rev ? -v : v;
}

void handleChannels(const uint8_t *p) {
  // 16 channels x 11 bits, little-endian bit stream
  uint16_t ch[16];
  uint32_t bits = 0;
  int nbits = 0, idx = 0;
  for (int i = 0; i < 22 && idx < 16; i++) {
    bits |= (uint32_t)p[i] << nbits;
    nbits += 8;
    while (nbits >= 11 && idx < 16) {
      ch[idx++] = crsfToUs(bits & 0x7FF);
      bits >>= 11;
      nbits -= 11;
    }
  }

  // Channel order: which channel is roll / pitch / throttle / yaw
  static const uint8_t MAPS[2][4] = {
    // roll pitch thr yaw   (0-based channel index)
    { 0, 1, 2, 3 },     // 0: AETR  (FlySky default: 1 ail, 2 ele, 3 thr, 4 rud)
    { 1, 2, 0, 3 },     // 1: TAER  (1 thr, 2 ail, 3 ele, 4 rud)
  };
  const uint8_t *m = MAPS[constrain(g_set.rcMap, 0, 1)];

  portENTER_CRITICAL(&s_mux);
  memcpy(s_state.ch, ch, sizeof(ch));
  s_state.roll     = stick(ch[m[0]], g_set.rcRevRoll);
  s_state.pitch    = stick(ch[m[1]], g_set.rcRevPitch);
  s_state.yaw      = stick(ch[m[3]], g_set.rcRevYaw);
  float t = ((float)ch[m[2]] - 1000.0f) / 1000.0f;
  if (g_set.rcRevThrottle) t = 1.0f - t;
  s_state.throttle = constrain(t, 0.0f, 1.0f);
  s_state.frames++;
  portEXIT_CRITICAL(&s_mux);

  s_lastFrameMs = millis();
  s_everFrame = true;
}

void handleLinkStats(const uint8_t *p) {
  // [0] uplink RSSI ant1 (-dBm)  [1] ant2  [2] uplink LQ %  [3] SNR ...
  portENTER_CRITICAL(&s_mux);
  s_state.haveLinkStats = true;
  s_state.rssi = -(int8_t)p[0];
  s_state.lq = p[2];
  portEXIT_CRITICAL(&s_mux);
}

// Byte-by-byte CRSF parser. Kept separate from the task so it can be
// unit-tested on a PC.
uint8_t  p_buf[CRSF_MAX_LEN + 2];
uint8_t  p_pos = 0, p_need = 0;
uint32_t p_lastByteUs = 0;
uint32_t p_rateFrames = 0;

uint32_t p_bytes = 0;
void feed(uint8_t b, uint32_t nowUs) {
  p_bytes++;
  // A gap of >2 ms inside a frame means we lost sync: start over.
  if (p_pos > 0 && nowUs - p_lastByteUs > 2000) p_pos = 0;
  p_lastByteUs = nowUs;

  if (p_pos == 0) {
    if (b == 0xC8 || b == 0xEE || b == 0xEA || b == 0xEC) p_buf[p_pos++] = b;
    return;
  }
  if (p_pos == 1) {
    if (b < 2 || b > CRSF_MAX_LEN) { p_pos = 0; return; }   // bad length
    p_need = b;
    p_buf[p_pos++] = b;
    return;
  }
  p_buf[p_pos++] = b;
  if (p_pos < p_need + 2) return;

  // Full frame: [2] = type, [3..] = payload, last = crc
  p_pos = 0;
  if (crc8(p_buf + 2, p_need - 1) != p_buf[p_need + 1]) {
    portENTER_CRITICAL(&s_mux);
    s_state.crcErrors++;
    portEXIT_CRITICAL(&s_mux);
    return;
  }
  uint8_t type = p_buf[2];
  if (type == CRSF_TYPE_RC_CHANNELS && p_need >= 24) { handleChannels(p_buf + 3); p_rateFrames++; }
  else if (type == CRSF_TYPE_LINK_STATS && p_need >= 12) handleLinkStats(p_buf + 3);
}

void updateLink() {
  static uint32_t rateStartMs = millis();
  uint32_t nowMs = millis();
  uint32_t age = s_everFrame ? nowMs - s_lastFrameMs : UINT32_MAX;
  portENTER_CRITICAL(&s_mux);
  s_state.frameAgeMs = age;
  s_state.linkUp = s_everFrame && age < (uint32_t)g_set.rcTimeoutMs &&
                   !(s_state.haveLinkStats && s_state.lq == 0);
  if (nowMs - rateStartMs >= 1000) {
    s_state.frameRateHz = (uint16_t)(p_rateFrames * 1000 / (nowMs - rateStartMs));
    p_rateFrames = 0;
    rateStartMs = nowMs;
  }
  portEXIT_CRITICAL(&s_mux);
}

// Pin + baud candidates for the auto-detection
struct Probe { int8_t pin; uint32_t baud; };
const Probe PROBES[] = {
  { PIN_RC_A, CRSF_BAUD }, { PIN_RC_B, CRSF_BAUD },
  { PIN_RC_A, 416666 },    { PIN_RC_B, 416666 },     // some bridges round to this
  { PIN_RC_A, 115200 },    { PIN_RC_B, 115200 },     // hobby bridges sometimes use this
};
constexpr int N_PROBES = sizeof(PROBES) / sizeof(PROBES[0]);

void openUart(const Probe &p) {
  uart.end();
  uart.setRxBufferSize(512);
  uart.begin(p.baud, SERIAL_8N1, p.pin, -1);    // RX only: TX disabled
  p_pos = 0;
  portENTER_CRITICAL(&s_mux);
  s_state.rxPin = p.pin;
  s_state.baud = p.baud;
  portEXIT_CRITICAL(&s_mux);
}

void rcTask(void *) {
  int probe = 0;
  bool locked = false;
  openUart(PROBES[probe]);
  uint32_t probeStartMs = millis();
  uint32_t framesAtProbe = 0;

  uint16_t lowA = 0, lowB = 0;
  uint32_t diagStartMs = millis();

  for (;;) {
    while (uart.available()) feed(uart.read(), micros());
    updateLink();

    // Wiring diagnostics: sample both pins' levels
    uint8_t la = digitalRead(PIN_RC_A), lb = digitalRead(PIN_RC_B);
    if (!la) lowA++;
    if (!lb) lowB++;
    if (millis() - diagStartMs >= 1000) {
      portENTER_CRITICAL(&s_mux);
      s_state.lowA = lowA; s_state.lowB = lowB;
      portEXIT_CRITICAL(&s_mux);
      lowA = lowB = 0;
      diagStartMs = millis();
    }
    portENTER_CRITICAL(&s_mux);
    s_state.levelA = la; s_state.levelB = lb; s_state.bytes = p_bytes;
    portEXIT_CRITICAL(&s_mux);

    uint32_t now = millis();
    uint32_t frames = s_state.frames;            // only this task writes it
    if (!locked) {
      if (frames != framesAtProbe) {             // valid CRC frame: found it
        locked = true;
        portENTER_CRITICAL(&s_mux);
        s_state.locked = true;
        portEXIT_CRITICAL(&s_mux);
      } else if (now - probeStartMs >= RC_PROBE_MS) {
        probe = (probe + 1) % N_PROBES;          // nothing: try the next one
        openUart(PROBES[probe]);
        probeStartMs = now;
      }
    } else if (now - s_lastFrameMs > RC_RELOCK_MS) {
      // Locked, but the bridge went silent for a long time (unplugged,
      // rewired, powered off): search again. Later: never while armed.
      locked = false;
      portENTER_CRITICAL(&s_mux);
      s_state.locked = false;
      portEXIT_CRITICAL(&s_mux);
      framesAtProbe = frames;
      probeStartMs = now;
    }
    if (!locked) framesAtProbe = frames;

    vTaskDelay(1);   // ~1 ms: CRSF frames arrive every 4-20 ms
  }
}
} // namespace

void Rc::begin() {
  memset(&s_state, 0, sizeof(s_state));
  for (int i = 0; i < 16; i++) s_state.ch[i] = 1500;
  s_state.rxPin = -1;
  xTaskCreatePinnedToCore(rcTask, "rc", 3072, nullptr, RC_TASK_PRIORITY, nullptr, RC_TASK_CORE);
}

RcState Rc::state() {
  RcState s;
  portENTER_CRITICAL(&s_mux);
  s = s_state;
  portEXIT_CRITICAL(&s_mux);
  return s;
}
