#include "console.h"
#include "config.h"
#include "params.h"
#include "attitude.h"
#include "state.h"
#include "calib.h"
#include "rc.h"
#include "arming.h"
#include "motors.h"
#include "control.h"
#include "led.h"
#include "filters.h"

namespace {

enum class View { Status, Gyro, Accel, Angle, Quiet };
View     s_view = View::Status;
uint32_t s_telPeriodMs = 0;          // 0 = telemetry stream off
uint32_t s_lastTel = 0, s_lastSt = 0, s_lastView = 0;

char     s_line[96];
size_t   s_len = 0;
uint32_t s_lastCharMs = 0;

const char *FW_NAME = "diy-fc";
constexpr int FW_VERSION = 1;
constexpr int PROTO_VERSION = 1;

// ---------------------------------------------------------------------
//  Machine protocol
// ---------------------------------------------------------------------
const char *typeName(PType t) {
  switch (t) {
    case PType::Float: return "float";
    case PType::Int:   return "int";
    case PType::Color: return "color";
    default:           return "enum";
  }
}

void sendParam(const Param &p) {
  Serial.printf("#{\"t\":\"param\",\"k\":\"%s\",\"l\":\"%s\",\"g\":\"%s\",\"tab\":\"%s\",\"ty\":\"%s\","
                "\"v\":%.9g,\"min\":%.9g,\"max\":%.9g,\"st\":%.9g,\"def\":%.9g",
                p.key, p.label, p.group, p.tab, typeName(p.type),
                Params::get(p), p.min, p.max, p.step, p.def);
  if (p.row) Serial.printf(",\"row\":\"%s\"", p.row);
  if (p.col) Serial.printf(",\"col\":\"%s\"", p.col);
  if (p.help) Serial.printf(",\"help\":\"%s\"", p.help);
  if (p.options) {
    // "a|b|c" -> ["a","b","c"]
    Serial.print(",\"opt\":[\"");
    for (const char *c = p.options; *c; c++) {
      if (*c == '|') Serial.print("\",\"");
      else Serial.write(*c);
    }
    Serial.print("\"]");
  }
  Serial.println("}");
}

void sendAllParams() {
  for (int i = 0; i < Params::count(); i++) sendParam(Params::at(i));
  Serial.printf("#{\"t\":\"params_end\",\"n\":%d,\"dirty\":%d}\n", Params::count(), Params::dirty());
}

void sendOk(const char *cmd)  { Serial.printf("#{\"t\":\"ok\",\"cmd\":\"%s\"}\n", cmd); }
void sendErr(const char *msg) { Serial.printf("#{\"t\":\"err\",\"msg\":\"%s\"}\n", msg); }

void sendTelemetry() {
  FcSnapshot s = fcSnapshot();
  Serial.printf("#{\"t\":\"tel\",\"q\":[%.4f,%.4f,%.4f,%.4f],\"g\":[%.1f,%.1f,%.1f],\"a\":[%.3f,%.3f,%.3f]}\n",
                s.q[0], s.q[1], s.q[2], s.q[3],
                s.imu.gyro[0], s.imu.gyro[1], s.imu.gyro[2],
                s.imu.accel[0], s.imu.accel[1], s.imu.accel[2]);
}

void sendRc() {
  RcState r = Rc::state();
  Serial.printf("#{\"t\":\"rc\",\"up\":%d,\"age\":%ld,\"hz\":%u,\"n\":%lu,\"crc\":%lu,\"ls\":%d,\"lq\":%u,\"rssi\":%d,"
                "\"lk\":%d,\"pin\":%d,\"baud\":%lu,\"by\":%lu,\"lvA\":%u,\"lvB\":%u,\"loA\":%u,\"loB\":%u,\"s\":[%.3f,%.3f,%.3f,%.3f],\"ch\":[%u,%u,%u,%u,%u,%u,%u,%u]}\n",
                r.linkUp, r.frameAgeMs == UINT32_MAX ? -1L : (long)r.frameAgeMs, r.frameRateHz,
                (unsigned long)r.frames, (unsigned long)r.crcErrors, r.haveLinkStats, r.lq, r.rssi,
                r.locked, r.rxPin, (unsigned long)r.baud, (unsigned long)r.bytes,
                r.levelA, r.levelB, r.lowA, r.lowB, r.roll, r.pitch, r.yaw, r.throttle,
                r.ch[0], r.ch[1], r.ch[2], r.ch[3], r.ch[4], r.ch[5], r.ch[6], r.ch[7]);
}

void sendArm() {
  uint16_t m[4];
  Motors::lastValues(m);
  ControlDebug c = Control::debug();
  Arming::LinkStats ls = Arming::linkStats();
  Serial.printf("#{\"t\":\"arm\",\"armed\":%d,\"blk\":%u,\"dis\":%d,\"cnt\":%lu,\"mt\":%d,\"m\":[%u,%u,%u,%u],"
                "\"tgt\":[%.1f,%.1f],\"sp\":[%.0f,%.0f,%.0f],\"pid\":[%.3f,%.3f,%.3f],\"thr\":%.3f,\"gi\":%d,\"dpk\":[%.3f,%.3f,%.3f],\"fs\":%d,\"drops\":%lu,\"gap\":%lu,\"dn\":[%.0f,%.0f,%.0f,%.0f,%.0f,%.0f]}\n",
                Arming::armed(), Arming::blockers(), (int)Arming::lastDisarm(), (unsigned long)Arming::armCount(),
                Arming::motorTestActive(), m[0], m[1], m[2], m[3],
                c.targetRollDeg, c.targetPitchDeg, c.rateSp[0], c.rateSp[1], c.rateSp[2],
                c.pid[0], c.pid[1], c.pid[2], c.throttle, c.groundIdle, c.dPeak[0], c.dPeak[1], c.dPeak[2],
                Arming::inFailsafe(), (unsigned long)ls.drops, (unsigned long)ls.maxGapMs,
                GyroFilter::notchHz(0, 0), GyroFilter::notchHz(0, 1), GyroFilter::notchHz(1, 0),
                GyroFilter::notchHz(1, 1), GyroFilter::notchHz(2, 0), GyroFilter::notchHz(2, 1));
}

void sendStatus() {
  FcSnapshot s = fcSnapshot();
  ImuStats st = Imu::stats();
  float b[3];
  Imu::gyroBias(b);
  Serial.printf("#{\"t\":\"st\",\"up\":%lu,\"who\":%u,\"h\":%d,\"att\":%d,\"cal\":%d,\"calr\":%u,"
                "\"bias\":[%.2f,%.2f,%.2f],\"tmp\":%.1f,\"n\":%lu,\"dtmin\":%lu,\"dtmax\":%lu,"
                "\"miss\":%lu,\"to\":%lu,\"be\":%lu,\"rd\":%lu,\"lat\":%lu,\"dirty\":%d,"
                "\"src\":\"%s\",\"irq\":%lu,\"sw\":%lu,\"spur\":%lu,\"gbv\":%d,\"acal\":%d,\"calp2p\":%.2f}\n",
                (unsigned long)millis(), Imu::whoAmI(), Imu::healthy(), s.attReady,
                (int)Imu::gyroCalState(), Imu::gyroCalRetries(), b[0], b[1], b[2], s.imu.tempC,
                (unsigned long)st.samples, (unsigned long)(st.dtMinUs == UINT32_MAX ? 0 : st.dtMinUs),
                (unsigned long)st.dtMaxUs, (unsigned long)st.missed, (unsigned long)st.timeouts,
                (unsigned long)st.busErrors, (unsigned long)st.readUsMax,
                (unsigned long)fcLatencyMaxUs(), Params::dirty(),
                Imu::intMode() ? "int" : "poll", (unsigned long)Imu::intRateHz(),
                (unsigned long)st.modeSwitches, (unsigned long)st.spurious,
                Imu::gyroBiasValid(), Calib::accCalibrated(), Imu::gyroCalLastP2P());
}

void sendAcal(const char *ev) {
  float o[3], sc[3];
  Imu::getAccelCal(o, sc);
  Serial.printf("#{\"t\":\"acal\",\"ev\":\"%s\",\"active\":%d,\"mask\":%u,\"ok\":%d,"
                "\"off\":[%.4f,%.4f,%.4f],\"scale\":[%.4f,%.4f,%.4f]}\n",
                ev, Calib::accActive(), Calib::accMask(), Calib::accCalibrated(),
                o[0], o[1], o[2], sc[0], sc[1], sc[2]);
}

void handleAcal(const char *sub) {
  if (!sub || !strcmp(sub, "state")) { sendAcal("state"); return; }
  if (!strcmp(sub, "start"))  { Calib::accStart();  sendAcal("state"); return; }
  if (!strcmp(sub, "cancel")) { Calib::accCancel(); sendAcal("state"); return; }
  if (!strcmp(sub, "clear"))  { Calib::accClear();  sendAcal("cleared"); return; }
  if (!strcmp(sub, "cap")) {
    if (Calib::accCapture()) sendAcal("capturing");
    else sendErr("acal: start a calibration first (or a capture is already running)");
    return;
  }
  if (!strcmp(sub, "done")) {
    char msg[96];
    float err;
    if (Calib::accFinish(msg, sizeof(msg), err)) sendAcal("done");
    else Serial.printf("#{\"t\":\"acal\",\"ev\":\"failed\",\"msg\":\"%s\",\"mask\":%u}\n", msg, Calib::accMask());
    return;
  }
  sendErr("acal: unknown sub-command");
}

// Report the end of an accel capture as soon as it happens
void pollAcal() {
  int face = -1;
  switch (Calib::accCapturePoll(face)) {
    case 1:
      Serial.printf("#{\"t\":\"acal\",\"ev\":\"captured\",\"face\":%d,\"name\":\"%s\",\"active\":1,\"mask\":%u}\n",
                    face, Calib::faceName(face), Calib::accMask());
      break;
    case 2: sendAcal("moved");  break;
    case 3: sendAcal("tilted"); break;
    default: break;
  }
}

void handleMachine(char *line) {
  char *cmd = strtok(line + 1, " \t");
  if (!cmd) return;

  // While armed, refuse anything that could upset the flight: recalibrating,
  // rebooting, resetting, or changing sensor/receiver setup mid-air.
  if (Arming::armed()) {
    static const char *BLOCKED[] = { "cal", "acal", "defaults", "reboot", "level", "save" };
    for (const char *b : BLOCKED)
      if (!strcmp(cmd, b)) { sendErr("not while armed: disarm first"); return; }
  }

  if (!strcmp(cmd, "hello")) {
    s_view = View::Quiet;
    Serial.printf("#{\"t\":\"hello\",\"fw\":\"%s\",\"ver\":%d,\"proto\":%d}\n", FW_NAME, FW_VERSION, PROTO_VERSION);
  } else if (!strcmp(cmd, "params")) {
    sendAllParams();
  } else if (!strcmp(cmd, "set")) {
    char *key = strtok(nullptr, " \t");
    char *val = strtok(nullptr, " \t");
    const Param *p = key ? Params::find(key) : nullptr;
    if (!p || !val) { sendErr("set: unknown key or missing value"); return; }
    if (Arming::armed() && strcmp(p->tab, "pid") != 0 && strcmp(p->tab, "led") != 0) { sendErr("only PID and Lighting settings can change while armed"); return; }
    float v = Params::set(*p, strtof(val, nullptr));
    Serial.printf("#{\"t\":\"pv\",\"k\":\"%s\",\"v\":%.9g,\"dirty\":%d}\n", p->key, v, Params::dirty());
  } else if (!strcmp(cmd, "save")) {
    // Flash writes pause both CPU cores for a few ms: never while armed.
    if (Arming::armed()) sendErr("save: disarm first");
    else if (Params::save()) sendOk("save"); else sendErr("save failed");
  } else if (!strcmp(cmd, "defaults")) {
    Params::loadDefaults();
    sendAllParams();
  } else if (!strcmp(cmd, "cal")) {
    Imu::requestGyroCal();
    sendOk("cal");
  } else if (!strcmp(cmd, "yaw")) {
    Attitude::resetYaw();
    sendOk("yaw");
  } else if (!strcmp(cmd, "reset")) {
    Imu::resetStats();
    fcResetLatency();
    sendOk("reset");
  } else if (!strcmp(cmd, "mt")) {
    // $mt <m1> <m2> <m3> <m4>  (0..1000 = 0..100 % of mt_max)   |   $mt stop
    char *a = strtok(nullptr, " \t");
    if (!a || !strcmp(a, "stop")) { Arming::stopMotorTest(); sendOk("mt"); return; }
    uint16_t pm[4] = { (uint16_t)atoi(a), 0, 0, 0 };
    for (int i = 1; i < 4; i++) { char *v = strtok(nullptr, " \t"); pm[i] = v ? (uint16_t)atoi(v) : 0; }
    if (!Arming::setMotorTest(pm)) sendErr("motor test refused: armed");
  } else if (!strcmp(cmd, "level")) {
    // Quad on a level floor: whatever tilt we measure now is mounting error.
    if (Arming::armed()) { sendErr("level: disarm first"); return; }
    FcSnapshot snap = fcSnapshot();
    float r, p, y;
    Attitude::toEuler(snap.q, r, p, y);
    if (fabsf(r) > 15 || fabsf(p) > 15) { sendErr("level: tilted more than 15 deg - is the quad on a level floor?"); return; }
    Params::set(*Params::find("trim_roll"), r);
    Params::set(*Params::find("trim_pitch"), p);
    Params::save();
    Serial.printf("#{\"t\":\"pv\",\"k\":\"trim_roll\",\"v\":%g,\"dirty\":0}\n", g_set.trimRoll);
    Serial.printf("#{\"t\":\"pv\",\"k\":\"trim_pitch\",\"v\":%g,\"dirty\":0}\n", g_set.trimPitch);
    sendOk("level");
  } else if (!strcmp(cmd, "ledprev")) {
    // Lighting tab: show the in-flight pattern on the board for N seconds (0 = stop)
    char *sec = strtok(nullptr, " \t");
    Led::preview(sec ? constrain(atoi(sec), 0, 60) : 15);
    sendOk("ledprev");
  } else if (!strcmp(cmd, "last")) {
    // Why did the last recorded flight end? (survives power-off)
    uint32_t r, d, g, ms;
    if (Control::bbLastFlight(r, d, g, ms))
      Serial.printf("#{\"t\":\"last\",\"dis\":%lu,\"drops\":%lu,\"gap\":%lu,\"ms\":%lu}\n",
                    (unsigned long)r, (unsigned long)d, (unsigned long)g, (unsigned long)ms);
    else Serial.printf("#{\"t\":\"last\",\"dis\":-1}\n");
  } else if (!strcmp(cmd, "bbtest")) {
    if (Arming::armed()) { sendErr("disarm first"); return; }
    Control::bbSelfTest();
    sendOk("bbtest");
  } else if (!strcmp(cmd, "bb")) {
    // Dump the blackbox (last armed period), 25 samples per line.
    if (Arming::armed()) { sendErr("bb: disarm first"); return; }
    int n = Control::bbSavedCount();
    Serial.printf("#{\"t\":\"bb\",\"n\":%d,\"f\":%d,\"hz\":%d}\n", n, BB_FIELDS, IMU_RATE_HZ);
    static char buf[4 * ((32 * BB_FIELDS * 2 + 2) / 3) + 8];
    for (int i = 0; i < n; i += 25) {
      int k = min(25, n - i);
      Control::bbChunk(i, k, buf);
      Serial.printf("#{\"t\":\"bbd\",\"i\":%d,\"d\":\"%s\"}\n", i, buf);
    }
    sendOk("bb");
  } else if (!strcmp(cmd, "disarm")) {
    Arming::requestDisarm();
    sendOk("disarm");
  } else if (!strcmp(cmd, "acal")) {
    handleAcal(strtok(nullptr, " \t"));
  } else if (!strcmp(cmd, "stream")) {
    char *hz = strtok(nullptr, " \t");
    int f = hz ? atoi(hz) : 0;
    if (f > TELEMETRY_HZ_MAX) f = TELEMETRY_HZ_MAX;
    s_telPeriodMs = (f > 0) ? 1000 / f : 0;
    sendOk("stream");
  } else if (!strcmp(cmd, "reboot")) {
    sendOk("reboot");
    Serial.flush();
    delay(100);
    ESP.restart();
  } else {
    sendErr("unknown command");
  }
}

// ---------------------------------------------------------------------
//  Human console
// ---------------------------------------------------------------------
const char *calText(GyroCal c) {
  switch (c) {
    case GyroCal::Done:    return "OK";
    case GyroCal::Running: return "RUNNING (keep still)";
    default:               return "NOT DONE";
  }
}

void printStatus() {
  FcSnapshot snap = fcSnapshot();
  const ImuSample &s = snap.imu;
  ImuStats st = Imu::stats();
  float r, p, y, bias[3];
  Attitude::toEuler(snap.q, r, p, y);
  Imu::gyroBias(bias);

  Serial.println("------------------------------------------------------------");
  Serial.printf("Gyro  [dps]  roll %+7.2f  pitch %+7.2f  yaw %+7.2f\n", s.gyro[0], s.gyro[1], s.gyro[2]);
  Serial.printf("Accel [g]    X(fwd) %+5.2f  Y(right) %+5.2f  Z(down) %+5.2f   |a| %.3f\n",
                s.accel[0], s.accel[1], s.accel[2],
                sqrtf(s.accel[0] * s.accel[0] + s.accel[1] * s.accel[1] + s.accel[2] * s.accel[2]));
  Serial.printf("Attitude     roll %+6.1f (%s)   pitch %+6.1f (%s)   yaw %+6.1f\n",
                r, fabsf(r) < 3 ? "level" : (r > 0 ? "RIGHT side down" : "LEFT side down"),
                p, fabsf(p) < 3 ? "level" : (p > 0 ? "NOSE up" : "NOSE down"), y);
  Serial.printf("Gyro cal     %s  retries %u  bias %+.2f %+.2f %+.2f dps   temp %.1f C\n",
                calText(Imu::gyroCalState()), Imu::gyroCalRetries(), bias[0], bias[1], bias[2], s.tempC);
  Serial.printf("Timing       samples %lu  dt %lu..%lu us  missed %lu  timeouts %lu  busErr %lu\n",
                (unsigned long)st.samples,
                (unsigned long)(st.dtMinUs == UINT32_MAX ? 0 : st.dtMinUs), (unsigned long)st.dtMaxUs,
                (unsigned long)st.missed, (unsigned long)st.timeouts, (unsigned long)st.busErrors);
  Serial.printf("             SPI read max %lu us   IRQ->done latency max %lu us   healthy %s\n",
                (unsigned long)st.readUsMax, (unsigned long)fcLatencyMaxUs(), Imu::healthy() ? "yes" : "NO");
  Serial.printf("Timing src   %s   INT pin %lu Hz   switches %lu   spurious %lu\n",
                Imu::intMode() ? "INT pin" : "POLLING (INT not detected)", (unsigned long)Imu::intRateHz(),
                (unsigned long)st.modeSwitches, (unsigned long)st.spurious);
  {
    RcState r = Rc::state();
    if (r.frames == 0)
      Serial.printf("Receiver     NO CRSF DATA (searching GPIO%d/%d, now GPIO%d @ %lu)\n",
                    PIN_RC_A, PIN_RC_B, r.rxPin, (unsigned long)r.baud);
    else
      Serial.printf("Receiver     GPIO%d @ %lu  %s  %u Hz  crcErr %lu  roll %+.2f pitch %+.2f yaw %+.2f thr %.2f  ch5 %u ch6 %u\n",
                    r.rxPin, (unsigned long)r.baud, r.linkUp ? "LINK OK" : "SIGNAL LOST", r.frameRateHz, (unsigned long)r.crcErrors,
                    r.roll, r.pitch, r.yaw, r.throttle, r.ch[4], r.ch[5]);
  }
}

void handleHuman(const char *line) {
  for (const char *c = line; *c; c++) {
    switch (*c) {
      case 's': s_view = View::Status; break;
      case 'g': s_view = View::Gyro;   break;
      case 'a': s_view = View::Accel;  break;
      case 'o': s_view = View::Angle;  break;
      case 'q': s_view = View::Quiet;  break;
      case 'c': if (Arming::armed()) Serial.println(">> not while armed"); else { Imu::requestGyroCal(); Serial.println(">> gyro calibration: keep still"); } break;
      case 'y': Attitude::resetYaw();  Serial.println(">> yaw reset"); break;
      case 'r': Imu::resetStats(); fcResetLatency(); Serial.println(">> stats reset"); break;
      default: break;
    }
  }
}

void handleLine() {
  s_line[s_len] = 0;
  if (s_len > 0) {
    if (s_line[0] == '$') handleMachine(s_line);
    else                  handleHuman(s_line);
  }
  s_len = 0;
}

void readInput() {
  while (Serial.available()) {
    char c = Serial.read();
    s_lastCharMs = millis();
    if (c == '\n' || c == '\r') { handleLine(); continue; }
    if (s_len < sizeof(s_line) - 1) s_line[s_len++] = c;
  }
  // Serial Monitor set to "No line ending": run human commands anyway
  if (s_len > 0 && s_line[0] != '$' && millis() - s_lastCharMs > 50) handleLine();
}

void printView(uint32_t now) {
  uint32_t period = (s_view == View::Status) ? 500 : 20;
  if (s_view == View::Quiet || now - s_lastView < period) return;
  s_lastView = now;

  FcSnapshot s = fcSnapshot();
  switch (s_view) {
    case View::Status: printStatus(); break;
    case View::Gyro:
      Serial.printf("roll_rate:%.2f,pitch_rate:%.2f,yaw_rate:%.2f\n", s.imu.gyro[0], s.imu.gyro[1], s.imu.gyro[2]);
      break;
    case View::Accel:
      Serial.printf("ax:%.3f,ay:%.3f,az:%.3f\n", s.imu.accel[0], s.imu.accel[1], s.imu.accel[2]);
      break;
    case View::Angle: {
      float r, p, y;
      Attitude::toEuler(s.q, r, p, y);
      Serial.printf("roll:%.1f,pitch:%.1f,yaw:%.1f\n", r, p, y);
      break;
    }
    default: break;
  }
}

} // namespace

void Console::begin() {
  Serial.println("Human commands: s=status g=gyro a=accel o=angles c=cal y=yaw0 r=reset q=quiet");
  Serial.println("Configurator: open configurator/index.html in Chrome or Edge");
}

void Console::poll() {
  readInput();
  pollAcal();
  uint32_t now = millis();
  if (s_telPeriodMs && now - s_lastTel >= s_telPeriodMs) {
    s_lastTel = now;
    sendTelemetry();
    static bool odd = false;
    if ((odd = !odd)) sendRc();          // receiver at half the telemetry rate
    else sendArm();                      // arming + motors on the other half
  }
  if (s_telPeriodMs && now - s_lastSt >= 500)            { s_lastSt = now;  sendStatus(); }
  printView(now);
}
