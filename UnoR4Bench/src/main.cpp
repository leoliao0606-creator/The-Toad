// GM5208-12 bench firmware for an Arduino UNO R4 WiFi + SimpleFOC Mini v1.
// Text protocol over USB serial (see README.md). Every motion has a device-side
// deadline, and the motor disables itself on heartbeat loss, encoder loss, a
// travel/speed trip or an exhausted thermal budget.
#include <Arduino.h>
#include <SimpleFOC.h>
#include <EEPROM.h>
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#if __has_include(<WDT.h>)
#include <WDT.h>
#define HAVE_WDT 1
#endif

// ---------------------------------------------------------------- encoder ---
// AS5048A PWM output: one ~1.1 kHz frame is 4119 encoder clocks (12 init high,
// 4 error, 4095 data, 8 exit low), so counts = high / period * 4119 - 16.
// D2's edges are timestamped with the 48 MHz DWT cycle counter inside a pin
// interrupt, so the pulse timing is accurate to well under a microsecond.
static bool g_dwtOk = false;
static uint32_t g_cyclesPerUs = 48;
static inline uint32_t cycleNow() {
  return g_dwtOk ? DWT->CYCCNT : micros() * g_cyclesPerUs;
}

static volatile uint32_t g_riseCyc = 0, g_fallCyc = 0, g_period = 0, g_high = 0;
static volatile uint32_t g_frames = 0, g_bad = 0, g_frameUs = 0;
static volatile bool g_haveRise = false, g_fell = false;

static void encoderIsr() {
  const uint32_t c = cycleNow();
  const bool level = digitalRead(PIN_ENC);
  if (level) {
    if (g_haveRise) {
      const uint32_t period = c - g_riseCyc, high = g_fallCyc - g_riseCyc;
      if (g_fell && period > 500 * g_cyclesPerUs && period < 2000 * g_cyclesPerUs && high < period) {
        g_period = period; g_high = high; g_frameUs = micros(); ++g_frames;
      } else {
        ++g_bad;
      }
    }
    g_riseCyc = c; g_haveRise = true; g_fell = false;
  } else if (g_haveRise) {
    g_fallCyc = c; g_fell = true;
  }
}

struct EncoderSnapshot { uint32_t frames, bad, frameUs, period, high; float counts; };
static EncoderSnapshot encoderSnapshot() {
  EncoderSnapshot s;
  noInterrupts();
  s.frames = g_frames; s.bad = g_bad; s.frameUs = g_frameUs; s.period = g_period; s.high = g_high;
  interrupts();
  s.counts = s.period ? float(s.high) * 4119.0f / float(s.period) - 16.0f : -1.0f;
  return s;
}

class PwmSensor : public Sensor {
 public:
  bool failed = true;
  uint32_t errors = 0;
  float cachedVelocity() const { return velocity; }

  void begin() {
    if (g_cyclesPerUs == 0) g_cyclesPerUs = 48;
    pinMode(PIN_ENC, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_ENC), encoderIsr, CHANGE);
    const uint32_t t0 = millis();
    while (g_frames < 4 && millis() - t0 < 150) {}
    probe();
    Sensor::init();
  }
  // Fresh validity check; clears `failed` only when frames are arriving.
  bool probe() {
    const EncoderSnapshot s = encoderSnapshot();
    failed = !(s.frames > 0 && micros() - s.frameUs < STALE_FRAME_US);
    if (failed) ++errors; else getSensorAngle();
    return !failed;
  }
  // Near the 0/4095 wrap one PWM phase is only 2-4 us long, shorter than the pin
  // interrupt's entry time, so frames there are dropped or misread. Allow a longer
  // gap while the last good angle sits in that zone, and reject readings that jump
  // further than the shaft can move between frames (a misread), resyncing if the
  // jump persists (a real move).
  float getSensorAngle() override {
    const EncoderSnapshot s = encoderSnapshot();
    const bool nearWrap = lastCounts_ < WRAP_ZONE_COUNTS || lastCounts_ > 4095 - WRAP_ZONE_COUNTS;
    const uint32_t staleUs = nearWrap ? WRAP_STALE_US : STALE_FRAME_US;
    if (!s.frames || micros() - s.frameUs > staleUs) {
      if (!failed) ++errors;
      failed = true;
      return lastAngle_;
    }
    if (s.frames == lastFrame_) return lastAngle_;
    lastFrame_ = s.frames;
    const float counts = constrain(s.counts, 0.0f, 4095.0f);
    const float angle = counts * (_2PI / 4096.0f);
    if (haveAngle_) {
      const float jump = fabsf(_normalizeAngle(angle - lastAngle_ + _PI) - _PI);
      if (jump > MAX_FRAME_JUMP_RAD && ++rejects_ < 8) { ++glitches; return lastAngle_; }
    }
    rejects_ = 0; haveAngle_ = true;
    lastAngle_ = angle; lastCounts_ = counts;
    frameUs_ = s.frameUs;
    return lastAngle_;
  }
  uint32_t glitches = 0;
  // Stamp each sample with its capture time so the velocity estimate uses the
  // true frame spacing, not how often loop() happens to run.
  void update() override {
    Sensor::update();
    angle_prev_ts = long(frameUs_);
  }
 private:
  float lastAngle_ = 0.0f, lastCounts_ = 2048.0f;
  uint32_t frameUs_ = 0, lastFrame_ = 0;
  int rejects_ = 0;
  bool haveAngle_ = false;
};

// ----------------------------------------------------------------- motor ---
BLDCDriver3PWM driver(PIN_IN1, PIN_IN2, PIN_IN3, PIN_EN);
BLDCMotor motor(POLE_PAIRS);
PwmSensor sensor;

enum class Fault : uint8_t { NONE, SENSOR, TIMEOUT, THERMAL, CALIBRATION, ESTOP, GUARD, DRIVER };
static const char* faultName(Fault f) {
  switch (f) {
    case Fault::NONE: return "NONE";
    case Fault::SENSOR: return "SENSOR";
    case Fault::TIMEOUT: return "COMMAND_TIMEOUT";
    case Fault::THERMAL: return "THERMAL";
    case Fault::CALIBRATION: return "CALIBRATION";
    case Fault::ESTOP: return "ESTOP";
    case Fault::GUARD: return "GUARD";
    case Fault::DRIVER: return "DRIVER";
  }
  return "UNKNOWN";
}

struct State {
  bool hardwareReady = false, calibrated = false, active = false, positionMode = true;
  bool estop = true;
  Fault fault = Fault::ESTOP;
  float supply = DEFAULT_SUPPLY_V, vlimit = 3.0f, vellimit = 8.0f, align = 2.0f;
  float origin = 0, userTarget = 0, driveVolts = 0;
  float ohms = DEFAULT_PHASE_OHMS, ke = DEFAULT_KE;
  float heat = 0, heatBudget = DEFAULT_HEAT_BUDGET_J, coolW = DEFAULT_COOL_W, power = 0;
  float guardTravel = 20.0f, guardSpeed = 40.0f;
  float inactiveVel = 0;
  uint32_t lastBeat = 0;
} S;

static float maxVlimit() { return S.supply * SQRT3_INV; }
static float dirSign() { return S.calibrated ? float(int(motor.sensor_direction)) : 1.0f; }
static float mechanical() { return dirSign() * sensor.getAngle(); }
static float position() { return mechanical() - S.origin; }
static float velocityNow() { return S.active ? motor.shaft_velocity : S.inactiveVel; }

static void setVoltageLimit(float v) {
  S.vlimit = v;
  motor.voltage_limit = v;
  motor.PID_velocity.limit = v;
}

static void applyLimits() {
  driver.voltage_power_supply = S.supply;
  driver.voltage_limit = S.supply;  // full-supply SVPWM range; motor.voltage_limit is the real cap
  motor.voltage_limit = S.vlimit;
  motor.PID_velocity.limit = S.vlimit;
  motor.velocity_limit = S.vellimit;
  motor.P_angle.limit = S.vellimit;
  motor.voltage_sensor_align = S.align;
}

// ----------------------------------------------------------------- output ---
static char txBuffer[8192];
static size_t txHead = 0, txTail = 0;
static uint32_t txDropped = 0;

static void reply(const char* format, ...) {
  char message[512];
  va_list args;
  va_start(args, format);
  int length = vsnprintf(message, sizeof(message) - 1, format, args);
  va_end(args);
  if (length < 0 || size_t(length) >= sizeof(message) - 1) { ++txDropped; return; }
  message[length++] = '\n';
  const size_t freeBytes = (txTail + sizeof(txBuffer) - txHead - 1) % sizeof(txBuffer);
  if (freeBytes < size_t(length)) { ++txDropped; return; }
  for (int i = 0; i < length; ++i) { txBuffer[txHead] = message[i]; txHead = (txHead + 1) % sizeof(txBuffer); }
}

// On the UNO R4 WiFi, Serial is a 115200-baud UART to the ESP32-S3, which is the
// USB bridge. UART::write() returns once its last byte enters the shift register,
// still unsent; starting another write within one byte-time (87 us) restarts the
// transmitter and loses that byte. Sending one byte per >= 100 us never clobbers
// a byte in flight, never blocks the control loop, and gives ~10 KB/s.
static void flushReplies() {
  static uint32_t lastByteUs = 0;
  if (txTail == txHead) return;
  const uint32_t now = micros();
  if (now - lastByteUs < 100) return;
  lastByteUs = now;
  Serial.write(uint8_t(txBuffer[txTail]));
  txTail = (txTail + 1) % sizeof(txBuffer);
}

// ------------------------------------------------------- activity state ---
struct Calibration { bool running = false; int stage = 0; uint32_t stageStart = 0, started = 0; float startAngle = 0, middleAngle = 0; } cal;
struct OpenSweep { bool running = false; uint32_t started = 0, duration = 0; float volts = 1, revs = 1; } openSweep;
enum class Profile : uint8_t { HOLD, STEP, OSC, SPEED, SINE };
struct Test {
  bool running = false;
  Profile profile = Profile::HOLD;
  uint32_t started = 0, duration = 0, overspeedSince = 0;
  float startPos = 0, amp = 0, speed = 0, freq = 1, vStart = 0, vEnd = 0, vSaved = 0;
  int cycles = 1;
  bool savedPositionMode = true;
} test;
struct Telemetry { bool on = false; uint32_t started = 0, duration = 0, period = 20, last = 0; } telem;
static uint32_t loopLastUs = 0, loopWorstUs = 0;

static bool idle() { return !S.active && !cal.running && !openSweep.running && !test.running; }

static void endTest(bool restoreMode = true) {
  if (!test.running) return;
  test.running = false;
  setVoltageLimit(test.vSaved);
  motor.feed_forward_velocity = 0;
  if (restoreMode) {
    S.positionMode = test.savedPositionMode;
    motor.controller = S.positionMode ? MotionControlType::angle : MotionControlType::velocity;
  }
  motor.PID_velocity.reset(); motor.P_angle.reset();
}

static void stopMotor(Fault fault) {
  const bool wasBusy = !idle();
  S.active = false;
  S.driveVolts = 0;
  if (S.hardwareReady) motor.disable();
  digitalWrite(PIN_EN, LOW);
  if (test.running) { endTest(); reply("EVENT TEST ABORTED"); }
  if (cal.running) { cal.running = false; S.calibrated = false; reply("EVENT CAL ABORTED"); }
  if (openSweep.running) { openSweep.running = false; reply("EVENT OPEN ABORTED"); }
  if (fault != Fault::NONE) {
    S.fault = fault;
    if (fault == Fault::SENSOR || fault == Fault::CALIBRATION) S.calibrated = false;
    reply("EVENT FAULT %s", faultName(fault));
  } else if (wasBusy) {
    (void)wasBusy;
  }
}

static void setTarget(float value) {
  S.userTarget = value;
  motor.target = value + (S.positionMode ? S.origin : 0);
}

// ---------------------------------------------------------- calibration ---
static void startCalibration() {
  S.calibrated = false;
  sensor.update();
  if (sensor.failed) { stopMotor(Fault::SENSOR); reply("ERR SENSOR"); return; }
  motor.sensor_direction = Direction::UNKNOWN;
  motor.zero_electric_angle = NOT_SET;
  motor.enable();
  cal = {true, 0, millis(), millis(), 0, 0};
  S.driveVolts = S.align;
  motor.setPhaseVoltage(S.align, 0, _3PI_2);
  S.lastBeat = millis();
  reply("OK CAL STARTED");
}

// Calibration for a rotor that rings under a static field (the base axis carries
// the whole arm: big inertia, little damping, ~1 Hz swing). The field is stepped
// slowly through CAL_POINTS electrical angles over one electrical turn and back;
// at each, the rotor is held CAL_HOLD_MS and its angle averaged over the last
// CAL_AVG_MS (more than one swing). Direction comes from the forward progression,
// and the zero offset is the circular mean of every point's estimate.
constexpr int CAL_POINTS = 6;
constexpr uint32_t CAL_MOVE_MS = 700, CAL_HOLD_MS = 3000, CAL_AVG_MS = 1500;
static float calMech[2 * CAL_POINTS + 1];

static float calElectrical(int point) {  // field angle for point 0..2N (out and back)
  const int k = point <= CAL_POINTS ? point : 2 * CAL_POINTS - point;
  return _3PI_2 + _2PI * float(k) / CAL_POINTS;
}

static void runCalibration() {
  if (!cal.running) return;
  static double sum = 0; static uint32_t count = 0;
  const uint32_t now = millis(), elapsed = now - cal.stageStart;
  if (sensor.failed) { stopMotor(Fault::SENSOR); return; }
  if (now - cal.started > (2 * CAL_POINTS + 1) * (CAL_MOVE_MS + CAL_HOLD_MS) + 3000) { stopMotor(Fault::CALIBRATION); return; }
  const int point = cal.stage / 2;           // even stage: move to point; odd stage: hold at it
  if (point > 2 * CAL_POINTS) return;
  const float from = point ? calElectrical(point - 1) : _3PI_2, to = calElectrical(point);
  if (cal.stage % 2 == 0) {
    motor.setPhaseVoltage(S.align, 0, from + (to - from) * fminf(float(elapsed) / CAL_MOVE_MS, 1.0f));
    if (elapsed >= CAL_MOVE_MS) { ++cal.stage; cal.stageStart = now; sum = 0; count = 0; }
    return;
  }
  if (elapsed >= CAL_HOLD_MS - CAL_AVG_MS) { sum += sensor.getAngle(); ++count; }
  if (elapsed < CAL_HOLD_MS) return;
  calMech[point] = count ? float(sum / count) : sensor.getAngle();
  ++cal.stage; cal.stageStart = now;
  if (point < 2 * CAL_POINTS) return;

  // All points measured. A heavy rotor may skip whole pole pitches between
  // points; a pitch is one electrical turn, so each point's zero estimate is
  // unaffected. Friction makes the rotor trail the field by the same angle on
  // the way out and the way back, in opposite directions: the out and back
  // estimates are averaged (the lag cancels) and each half must agree within
  // itself. Pick the encoder direction whose estimates agree best.
  const float pitch = _2PI / POLE_PAIRS;
  const float forward = calMech[CAL_POINTS] - calMech[0];
  float best = -1, zero = 0, dir = 1, lag = 0;
  for (float d : {1.0f, -1.0f}) {
    float c[2] = {0, 0}, sn[2] = {0, 0};
    for (int i = 0; i <= 2 * CAL_POINTS; ++i) {
      const float z = d * POLE_PAIRS * calMech[i] - (calElectrical(i) - _3PI_2);
      const int half = i < CAL_POINTS ? 0 : 1;  // the turn-around point belongs to the return
      c[half] += cosf(z); sn[half] += sinf(z);
    }
    const float agreeOut = sqrtf(c[0] * c[0] + sn[0] * sn[0]) / CAL_POINTS;
    const float agreeBack = sqrtf(c[1] * c[1] + sn[1] * sn[1]) / (CAL_POINTS + 1);
    const float agree = fminf(agreeOut, agreeBack);
    if (agree > best) {
      best = agree; dir = d;
      const float zOut = atan2f(sn[0], c[0]), zBack = atan2f(sn[1], c[1]);
      const float half = 0.5f * (_normalizeAngle(zBack - zOut + _PI) - _PI);
      zero = _normalizeAngle(zOut + half);
      lag = fabsf(half);
    }
  }
  const float agreement = best;
  if (agreement < 0.85f || lag > 1.2f) {
    reply("EVENT CAL BAD_SWEEP agreement=%.3f lag_deg_electrical=%.1f forward=%.5f expected=%.5f", agreement,
          lag * 57.2958f, forward, pitch);
    stopMotor(Fault::CALIBRATION);
    return;
  }
  motor.sensor_direction = dir > 0 ? Direction::CW : Direction::CCW;
  motor.zero_electric_angle = zero;
  if (!motor.initFOC() || sensor.failed) { stopMotor(sensor.failed ? Fault::SENSOR : Fault::CALIBRATION); return; }
  S.calibrated = true;
  S.origin = mechanical();
  S.userTarget = 0;
  motor.target = S.positionMode ? S.origin : 0;
  motor.disable();
  S.driveVolts = 0;
  cal.running = false;
  reply("EVENT CAL DONE direction=%d zero_electric=%.6f poles_est=%.2f agreement=%.3f friction_lag_deg_electrical=%.1f",
        int(motor.sensor_direction), motor.zero_electric_angle, fabsf(forward) > 0.01f ? _2PI / fabsf(forward) : 0.0f, agreement, lag * 57.2958f);
}

// Open-loop sweep for encoder linearity: the electrical angle advances at a
// constant rate (no encoder feedback); the host compares it with the encoder.
static void runOpenSweep() {
  if (!openSweep.running) return;
  const uint32_t elapsed = millis() - openSweep.started;
  if (elapsed >= openSweep.duration) {
    openSweep.running = false;
    motor.disable(); S.driveVolts = 0;
    reply("EVENT OPEN DONE");
    return;
  }
  const uint32_t holdMs = 800, movingMs = openSweep.duration - 2 * holdMs;
  float frac = 0;
  if (elapsed >= holdMs) frac = elapsed >= holdMs + movingMs ? 1.0f : float(elapsed - holdMs) / float(movingMs);
  const float electrical = _3PI_2 + frac * openSweep.revs * _2PI * POLE_PAIRS;
  motor.setPhaseVoltage(openSweep.volts, 0, _normalizeAngle(electrical));
  S.userTarget = frac * openSweep.revs * _2PI;  // commanded mechanical angle, for the log
}

// ------------------------------------------------------------ test profiles ---
static const char* profileName(Profile p) {
  switch (p) {
    case Profile::HOLD: return "HOLD";
    case Profile::STEP: return "STEP";
    case Profile::OSC: return "OSC";
    case Profile::SPEED: return "SPEED";
    case Profile::SINE: return "SINE";
  }
  return "?";
}

static uint32_t oscDurationMs(float amp, float speed, int cycles) {
  const float leg = fabsf(amp) / speed, dwell = 0.3f;
  return uint32_t((cycles * (2 * leg + 2 * dwell) + 0.4f) * 1000.0f);
}

// Position (rad) or velocity (rad/s) target and its rate for time t (s).
static void profileTarget(float t, float& value, float& rate) {
  const float T = test.duration / 1000.0f, frac = t / T;
  rate = 0;
  switch (test.profile) {
    case Profile::HOLD: value = 0; break;
    case Profile::STEP: value = (frac < 0.1f || frac >= 0.55f) ? 0 : test.amp; break;
    case Profile::SINE: {
      const float envelope = fmaxf(0.0f, fminf(1.0f, fminf(frac / 0.1f, (1.0f - frac) / 0.1f)));
      const float w = _2PI * test.freq;
      value = test.amp * envelope * sinf(w * t);
      rate = test.amp * envelope * w * cosf(w * t);
      break;
    }
    case Profile::SPEED:
      value = test.speed * fminf(1.0f, fminf(frac / 0.25f, (1.0f - frac) / 0.25f));
      if (value < 0 && test.speed > 0) value = 0;
      break;
    case Profile::OSC: {
      const float leg = fabsf(test.amp) / test.speed, dwell = 0.3f, cycle = 2 * leg + 2 * dwell;
      const float tc = fmodf(t, cycle), dir = test.amp < 0 ? -1.0f : 1.0f;
      if (tc < leg) { value = dir * test.speed * tc; rate = dir * test.speed; }
      else if (tc < leg + dwell) value = test.amp;
      else if (tc < 2 * leg + dwell) { value = test.amp - dir * test.speed * (tc - leg - dwell); rate = -dir * test.speed; }
      else value = 0;
      break;
    }
  }
}

static void startTest(Profile p, float amp, float speed, float freq, int cycles, uint32_t durationMs,
                      float vStart, float vEnd) {
  sensor.update();
  if (sensor.failed) { stopMotor(Fault::SENSOR); reply("ERR SENSOR"); return; }
  test = Test();
  test.profile = p; test.amp = amp; test.speed = speed; test.freq = freq; test.cycles = cycles;
  test.duration = durationMs; test.started = millis();
  test.vSaved = S.vlimit; test.vStart = vStart; test.vEnd = vEnd;
  test.savedPositionMode = S.positionMode;
  test.startPos = position();
  S.positionMode = p != Profile::SPEED;
  motor.controller = S.positionMode ? MotionControlType::angle : MotionControlType::velocity;
  motor.shaft_angle = mechanical();
  motor.shaft_velocity = 0;
  motor.PID_velocity.reset(); motor.P_angle.reset();
  motor.voltage.q = motor.voltage.d = 0;
  setTarget(S.positionMode ? test.startPos : 0);
  S.lastBeat = millis();
  test.running = true;
  motor.enable();
  S.active = true;
  if (vEnd > 0) setVoltageLimit(vStart);
  reply("OK TEST %s STARTED duration_ms=%lu start=%.5f vlimit=%.3f", profileName(p), (unsigned long)durationMs,
        test.startPos, S.vlimit);
}

static void runTest() {
  if (!test.running) return;
  const uint32_t now = millis(), elapsed = now - test.started;
  const float pos = position(), speed = motor.shaft_velocity;
  auto abort = [&](const char* kind, float value) {
    reply("EVENT TEST LIMIT kind=%s value=%.5f", kind, value);
    stopMotor(Fault::GUARD);
  };
  if (!isfinite(pos) || !isfinite(speed)) { abort("NONFINITE", 0); return; }
  if (fabsf(pos - test.startPos) > S.guardTravel && test.profile != Profile::SPEED) { abort("TRAVEL", pos - test.startPos); return; }
  if (fabsf(speed) > S.guardSpeed) {
    if (!test.overspeedSince) test.overspeedSince = now;
    if (now - test.overspeedSince >= 20) { abort("SPEED", speed); return; }
  } else test.overspeedSince = 0;
  if (elapsed >= test.duration) {
    S.active = false;
    motor.disable();
    S.driveVolts = 0;
    endTest();
    reply("EVENT TEST DONE");
    return;
  }
  float value, rate;
  profileTarget(elapsed / 1000.0f, value, rate);
  if (test.profile == Profile::SPEED) {
    motor.target = (test.speed < 0 ? -fabsf(value) : value);
    S.userTarget = motor.target;
  } else {
    setTarget(test.startPos + value);
    motor.feed_forward_velocity = rate;
  }
  if (test.vEnd > 0) setVoltageLimit(test.vStart + (test.vEnd - test.vStart) * float(elapsed) / float(test.duration));
}

// ---------------------------------------------------------------- thermal ---
static void updateThermal(float dt) {
  if (!S.active && !cal.running && !openSweep.running) S.driveVolts = 0;
  const float uq = S.active ? motor.voltage.q : S.driveVolts;
  const float w = S.active ? motor.shaft_velocity : 0.0f;
  const float iq = (uq - S.ke * w) / S.ohms;
  S.power = 1.5f * iq * iq * S.ohms;
  S.heat = fmaxf(0.0f, S.heat + (S.power - S.coolW) * dt);
  // 40 W is treated as a continuous rating: trip on the 0.5 s average (braking
  // spikes pass), with a hard instant limit at twice that.
  static float powerAvg = 0;
  powerAvg += (S.power - powerAvg) * fminf(1.0f, dt / POWER_AVG_S);
  if (idle()) powerAvg = 0;
  if (!idle() && S.power > MAX_POWER_PEAK_W) { reply("EVENT THERMAL power_w=%.1f peak", S.power); stopMotor(Fault::THERMAL); }
  else if (!idle() && powerAvg > MAX_POWER_W) { reply("EVENT THERMAL power_avg_w=%.1f", powerAvg); stopMotor(Fault::THERMAL); }
  else if (!idle() && S.heat > S.heatBudget) { reply("EVENT THERMAL heat_j=%.1f budget_j=%.1f", S.heat, S.heatBudget); stopMotor(Fault::THERMAL); }
}

// -------------------------------------------------------------- telemetry ---
static void emitTelemetry() {
  if (!telem.on) return;
  const uint32_t now = millis();
  if (now - telem.started >= telem.duration) { telem.on = false; reply("EVENT STREAM DONE"); return; }
  if (now - telem.last < telem.period) return;
  telem.last = now;
  reply("DATA %lu %.5f %.4f %.5f %.4f %d %d %lu %.1f %.3f", (unsigned long)now, position(), velocityNow(),
        S.userTarget, S.active ? motor.voltage.q : S.driveVolts, S.active, int(S.fault),
        (unsigned long)loopLastUs, S.heat, S.vlimit);
}

static void printStatus() {
  const EncoderSnapshot e = encoderSnapshot();
  reply("STATUS calibrated=%d enabled=%d mode=%s fault=%s pos=%.5f vel=%.4f target=%.5f supply=%.2f vlimit=%.3f "
        "vellimit=%.2f align=%.2f velpid=%.4f,%.4f,%.4f,%.1f pospid=%.4f,%.4f,%.4f filter=%.4f sensor_dt=%.4f "
        "ohms=%.2f ke=%.4f power_w=%.1f heat_j=%.1f budget_j=%.1f cool_w=%.1f guard=%.2f,%.1f frames=%lu bad=%lu "
        "sensor_ok=%d loop_us=%lu worst_us=%lu tx_dropped=%lu",
        S.calibrated, S.active, S.positionMode ? "POS" : "VEL", faultName(S.fault), position(), velocityNow(),
        S.userTarget, S.supply, S.vlimit, S.vellimit, S.align, motor.PID_velocity.P, motor.PID_velocity.I,
        motor.PID_velocity.D, motor.PID_velocity.output_ramp, motor.P_angle.P, motor.P_angle.I, motor.P_angle.D,
        motor.LPF_velocity.Tf, sensor.min_elapsed_time, S.ohms, S.ke, S.power, S.heat, S.heatBudget, S.coolW,
        S.guardTravel, S.guardSpeed, (unsigned long)e.frames, (unsigned long)e.bad, !sensor.failed,
        (unsigned long)loopLastUs, (unsigned long)loopWorstUs, (unsigned long)txDropped);
}

// ---------------------------------------------------------- saved calibration ---
struct SavedCal { uint32_t magic; int32_t direction; float zero; uint32_t poles; uint32_t sum; };
static constexpr uint32_t CAL_MAGIC = 0x52344331;
static uint32_t calSum(const SavedCal& r) {
  const uint8_t* b = reinterpret_cast<const uint8_t*>(&r);
  uint32_t h = 2166136261u;
  for (size_t i = 0; i < offsetof(SavedCal, sum); ++i) h = (h ^ b[i]) * 16777619u;
  return h;
}

// ---------------------------------------------------------------- commands ---
static bool number(const char* token, float& value) {
  char* end = nullptr;
  value = strtof(token, &end);
  return end != token && *end == '\0' && isfinite(value);
}

static void command(char* line) {
  char* tokens[10];
  int count = 0;
  char* state = nullptr;
  for (char* t = strtok_r(line, " \t", &state); t; t = strtok_r(nullptr, " \t", &state)) {
    if (count == 10) { reply("ERR TOO_MANY_ARGUMENTS"); return; }
    tokens[count++] = t;
  }
  if (!count) return;
  const char* cmd = tokens[0];
  float v[6] = {};
  auto numbers = [&](int first, int n) {
    if (count != first + n) return false;
    for (int i = 0; i < n; ++i) if (!number(tokens[first + i], v[i])) return false;
    return true;
  };
  if (!strcmp(cmd, "PING") && count == 1) { S.lastBeat = millis(); reply("PONG"); return; }
  if (!strcmp(cmd, "INFO") && count == 1) {
    reply("INFO R4_BENCH version=%d motor=GM5208-12 pole_pairs=%d pins=%d,%d,%d,en%d,enc%d rated_max_supply=%.1f "
          "max_power_w=%.0f dwt=%d cycles_per_us=%lu pwm_hz=%lu",
          FIRMWARE_VERSION, POLE_PAIRS, PIN_IN1, PIN_IN2, PIN_IN3, PIN_EN, PIN_ENC, RATED_MAX_SUPPLY_V,
          MAX_POWER_W, g_dwtOk, (unsigned long)g_cyclesPerUs, (unsigned long)PWM_HZ);
    return;
  }
  if (!strcmp(cmd, "ESTOP") && count == 1) { S.estop = true; stopMotor(Fault::ESTOP); reply("OK ESTOP"); return; }
  if (!strcmp(cmd, "STREAM")) {
    if (count == 2 && !strcmp(tokens[1], "OFF")) { telem.on = false; reply("OK STREAM OFF"); return; }
    if (numbers(1, 2) && v[0] >= 5 && v[0] <= 200 && v[1] >= 100 && v[1] <= 120000) {
      telem = {true, millis(), uint32_t(v[1]), uint32_t(1000.0f / v[0]), millis()};
      reply("OK STREAM STARTED hz=%.0f duration_ms=%.0f", v[0], v[1]);
    } else reply("ERR STREAM_RANGE");
    return;
  }
  if (!strcmp(cmd, "STATUS") && count == 1) { printStatus(); return; }
  if (!strcmp(cmd, "DIAG") && count == 1) {
    const EncoderSnapshot e = encoderSnapshot();
    const float tick = 1.0f / float(g_cyclesPerUs);
    reply("DIAG frames=%lu bad=%lu period_us=%.2f high_us=%.2f duty=%.5f counts=%.1f angle_deg=%.2f age_us=%lu "
          "pin_level=%d dwt=%d sensor_ok=%d", (unsigned long)e.frames, (unsigned long)e.bad, e.period * tick,
          e.high * tick, e.period ? float(e.high) / float(e.period) : 0.0f, e.counts,
          constrain(e.counts, 0.0f, 4095.0f) * (360.0f / 4096.0f), (unsigned long)(micros() - e.frameUs),
          digitalRead(PIN_ENC), g_dwtOk, !sensor.failed);
    return;
  }
  if (!strcmp(cmd, "CLEAR") && count == 1) {
    if (!idle()) { reply("ERR DISABLE_FIRST"); return; }
    if (S.heat > 0.5f * S.heatBudget && S.fault == Fault::THERMAL) { reply("ERR COOLING heat_j=%.1f", S.heat); return; }
    if (!sensor.probe()) { S.fault = Fault::SENSOR; reply("ERR SENSOR"); return; }
    S.estop = false; S.fault = Fault::NONE;
    reply("OK CLEAR"); return;
  }
  if (!strcmp(cmd, "DISABLE") && count == 1) { stopMotor(Fault::NONE); reply("OK DISABLE"); return; }
  if (!strcmp(cmd, "PIDV") && numbers(1, 4) && v[0] >= 0 && v[1] >= 0 && v[2] >= 0 && v[3] >= 0 && v[0] <= 100 &&
      v[1] <= 1000 && v[2] <= 10 && v[3] <= 100000) {
    motor.PID_velocity.P = v[0]; motor.PID_velocity.I = v[1]; motor.PID_velocity.D = v[2];
    motor.PID_velocity.output_ramp = v[3]; motor.PID_velocity.reset(); reply("OK PIDV"); return;
  }
  if (!strcmp(cmd, "PIDP") && numbers(1, 3) && v[0] >= 0 && v[1] >= 0 && v[2] >= 0 && v[0] <= 1000 && v[1] <= 1000 &&
      v[2] <= 100) {
    motor.P_angle.P = v[0]; motor.P_angle.I = v[1]; motor.P_angle.D = v[2]; motor.P_angle.reset(); reply("OK PIDP"); return;
  }
  if (!strcmp(cmd, "FILTER") && numbers(1, 1) && v[0] >= 0 && v[0] <= 1) { motor.LPF_velocity.Tf = v[0]; reply("OK FILTER"); return; }
  if (!strcmp(cmd, "SENSORDT") && numbers(1, 1) && v[0] >= 0.0001f && v[0] <= 0.02f) {
    sensor.min_elapsed_time = v[0]; reply("OK SENSORDT"); return;
  }
  if (!strcmp(cmd, "RES") && numbers(1, 1) && v[0] >= 1 && v[0] <= 100) { S.ohms = v[0]; reply("OK RES %.2f", v[0]); return; }
  if (!strcmp(cmd, "KE") && numbers(1, 1) && v[0] >= 0.01f && v[0] <= 2) { S.ke = v[0]; reply("OK KE %.4f", v[0]); return; }
  if (!strcmp(cmd, "THERMAL") && numbers(1, 2) && v[0] >= 20 && v[0] <= 1500 && v[1] >= 0 && v[1] <= 20) {
    S.heatBudget = v[0]; S.coolW = v[1]; reply("OK THERMAL budget_j=%.0f cool_w=%.1f", v[0], v[1]); return;
  }
  if (!strcmp(cmd, "THERMAL") && count == 2 && !strcmp(tokens[1], "RESET")) { S.heat = 0; reply("OK THERMAL RESET"); return; }
  if (!strcmp(cmd, "GUARD") && numbers(1, 2) && v[0] > 0 && v[0] <= 200 && v[1] > 0 && v[1] <= 100) {
    if (!idle()) { reply("ERR DISABLE_FIRST"); return; }
    S.guardTravel = v[0]; S.guardSpeed = v[1]; reply("OK GUARD travel_rad=%.2f speed_rad_s=%.1f", v[0], v[1]); return;
  }
  // Settings that change drive limits require everything stopped.
  if (!strcmp(cmd, "SUPPLY") && numbers(1, 1)) {
    if (!idle()) { reply("ERR DISABLE_FIRST"); return; }
    if (v[0] < 8 || v[0] > RATED_MAX_SUPPLY_V) { reply("ERR SUPPLY_8_TO_%.0f_RATED_MAX", RATED_MAX_SUPPLY_V); return; }
    S.supply = v[0];
    if (S.vlimit > maxVlimit()) S.vlimit = maxVlimit();
    applyLimits();
    reply("OK SUPPLY %.2f max_vlimit=%.3f", S.supply, maxVlimit()); return;
  }
  if (!strcmp(cmd, "VLIMIT") && numbers(1, 1)) {
    if (!idle()) { reply("ERR DISABLE_FIRST"); return; }
    if (v[0] <= 0 || v[0] > maxVlimit() + 1e-3f) { reply("ERR VLIMIT_MAX_%.3f_FOR_SUPPLY_%.2f", maxVlimit(), S.supply); return; }
    setVoltageLimit(v[0]); reply("OK VLIMIT %.3f", S.vlimit); return;
  }
  if (!strcmp(cmd, "VELLIMIT") && numbers(1, 1) && v[0] > 0 && v[0] <= MAX_SPEED_CAP) {
    if (!idle()) { reply("ERR DISABLE_FIRST"); return; }
    S.vellimit = v[0]; applyLimits(); reply("OK VELLIMIT %.2f", v[0]); return;
  }
  if (!strcmp(cmd, "ALIGN") && numbers(1, 1) && v[0] > 0 && v[0] <= MAX_ALIGN_V && v[0] <= maxVlimit() + 1e-3f) {
    if (!idle()) { reply("ERR DISABLE_FIRST"); return; }
    S.align = v[0]; S.calibrated = false; applyLimits(); reply("OK ALIGN %.2f", v[0]); return;
  }
  if (!strcmp(cmd, "MODE") && count == 2) {
    if (!idle()) { reply("ERR DISABLE_FIRST"); return; }
    if (!strcmp(tokens[1], "POS")) S.positionMode = true;
    else if (!strcmp(tokens[1], "VEL")) S.positionMode = false;
    else { reply("ERR MODE_POS_OR_VEL"); return; }
    motor.controller = S.positionMode ? MotionControlType::angle : MotionControlType::velocity;
    motor.PID_velocity.reset(); motor.P_angle.reset();
    reply("OK MODE %s", tokens[1]); return;
  }
  if (!strcmp(cmd, "ZERO") && count == 1) {
    if (!idle()) { reply("ERR DISABLE_FIRST"); return; }
    sensor.update();
    if (sensor.failed) { reply("ERR SENSOR"); return; }
    S.origin = mechanical(); setTarget(0); reply("OK ZERO"); return;
  }
  // EZERO: read or set the electrical zero offset (rad). Used to refine the
  // calibration under load; SAVECAL stores the current value.
  if (!strcmp(cmd, "EZERO") && count == 1) {
    reply("OK EZERO %.6f calibrated=%d", motor.zero_electric_angle, S.calibrated); return;
  }
  if (!strcmp(cmd, "EZERO") && numbers(1, 1)) {
    // Allowed while running so a held load is not dropped between steps; the
    // host changes it in small increments only.
    if (!S.calibrated || test.running) { reply("ERR CALIBRATE_FIRST"); return; }
    motor.zero_electric_angle = _normalizeAngle(v[0]);
    reply("OK EZERO %.6f", motor.zero_electric_angle); return;
  }
  if (!strcmp(cmd, "SAVECAL") && count == 1) {
    if (!idle() || !S.calibrated) { reply("ERR CALIBRATE_FIRST_AND_DISABLE"); return; }
    SavedCal r = {CAL_MAGIC, int32_t(int(motor.sensor_direction)), motor.zero_electric_angle, uint32_t(POLE_PAIRS), 0};
    r.sum = calSum(r);
    EEPROM.put(0, r);
    SavedCal back; EEPROM.get(0, back);
    reply(memcmp(&r, &back, sizeof(r)) ? "ERR EEPROM_WRITE" : "OK SAVECAL"); return;
  }
  if (!strcmp(cmd, "LOADCAL") && count == 1) {
    if (!idle() || S.estop || S.fault != Fault::NONE) { reply("ERR CLEAR_AND_DISABLE_FIRST"); return; }
    SavedCal r; EEPROM.get(0, r);
    if (r.magic != CAL_MAGIC || r.sum != calSum(r) || r.poles != uint32_t(POLE_PAIRS) ||
        (r.direction != 1 && r.direction != -1) || !isfinite(r.zero) || r.zero < 0 || r.zero >= _2PI) {
      reply("ERR NO_SAVED_CAL"); return;
    }
    if (!sensor.probe()) { S.fault = Fault::SENSOR; reply("ERR SENSOR"); return; }
    sensor.update();
    motor.sensor_direction = static_cast<Direction>(r.direction);
    motor.zero_electric_angle = r.zero;
    S.calibrated = true;
    S.origin = mechanical(); setTarget(0);
    motor.PID_velocity.reset(); motor.P_angle.reset();
    reply("OK LOADCAL direction=%ld zero_electric=%.6f", (long)r.direction, r.zero); return;
  }
  // Everything below moves the motor.
  const bool ready = idle() && !S.estop && S.fault == Fault::NONE && S.hardwareReady;
  if (!strcmp(cmd, "CAL") && count == 1) {
    if (!ready) { reply("ERR CLEARSTOP_FIRST"); return; }
    if (!sensor.probe()) { stopMotor(Fault::SENSOR); reply("ERR SENSOR"); return; }
    startCalibration(); return;
  }
  if (!strcmp(cmd, "OPEN") && numbers(1, 3) && v[0] >= 0.3f && v[0] <= S.vlimit + 1e-3f &&
      v[1] >= 0.25f && v[1] <= 4 && v[2] >= 4000 && v[2] <= 60000) {
    if (!ready) { reply("ERR CLEAR_AND_DISABLE_FIRST"); return; }
    S.calibrated = false;
    openSweep = {true, millis(), uint32_t(v[2]), v[0], v[1]};
    S.lastBeat = millis(); S.driveVolts = v[0];
    motor.enable();
    motor.setPhaseVoltage(v[0], 0, _3PI_2);
    reply("OK OPEN STARTED volts=%.2f revs=%.2f duration_ms=%.0f", v[0], v[1], v[2]); return;
  }
  if (!strcmp(cmd, "ENABLE") && count == 1) {
    if (!ready || !S.calibrated) { reply("ERR CLEAR_CALIBRATE_FIRST"); return; }
    if (!sensor.probe()) { stopMotor(Fault::SENSOR); reply("ERR SENSOR"); return; }
    sensor.update();
    motor.controller = S.positionMode ? MotionControlType::angle : MotionControlType::velocity;
    motor.shaft_angle = mechanical(); motor.shaft_velocity = 0;
    setTarget(S.positionMode ? position() : 0);
    motor.PID_velocity.reset(); motor.P_angle.reset();
    motor.voltage.q = motor.voltage.d = 0;
    motor.enable(); S.active = true; S.lastBeat = millis();
    reply("OK ENABLE"); return;
  }
  if (!strcmp(cmd, "TARGET") && (count == 2 || count == 3)) {
    float value = 0, rate = 0;
    if (!S.active || test.running) { reply("ERR ENABLE_FIRST"); return; }
    if (!number(tokens[1], value) || fabsf(value) > 1000 ||
        (count == 3 && (!S.positionMode || !number(tokens[2], rate) || fabsf(rate) > S.vellimit)) ||
        (!S.positionMode && fabsf(value) > MAX_SPEED_CAP)) { reply("ERR TARGET_RANGE"); return; }
    setTarget(value);
    motor.feed_forward_velocity = rate;
    S.lastBeat = millis(); reply("OK TARGET"); return;
  }
  if (!strcmp(cmd, "TEST") && count >= 3) {
    if (!ready || !S.calibrated) { reply("ERR CLEAR_CALIBRATE_FIRST"); return; }
    if (!sensor.probe()) { stopMotor(Fault::SENSOR); reply("ERR SENSOR"); return; }
    const char* p = tokens[1];
    if (!strcmp(p, "HOLD") && (count == 3 || count == 5)) {
      float ms, v0 = 0, v1 = 0;
      if (!number(tokens[2], ms) || ms < 500 || ms > MAX_TEST_MS ||
          (count == 5 && (!number(tokens[3], v0) || !number(tokens[4], v1) || v0 <= 0 || v1 < v0 || v1 > S.vlimit + 1e-3f))) {
        reply("ERR TEST_RANGE"); return;
      }
      startTest(Profile::HOLD, 0, 0, 1, 1, uint32_t(ms), v0, v1); return;
    }
    if (!strcmp(p, "STEP") && count == 4 && number(tokens[2], v[0]) && number(tokens[3], v[1]) && v[0] != 0 &&
        fabsf(v[0]) <= 2 * _2PI && v[1] >= 500 && v[1] <= MAX_TEST_MS) {
      startTest(Profile::STEP, v[0], 0, 1, 1, uint32_t(v[1]), 0, 0); return;
    }
    if (!strcmp(p, "SINE") && count == 5 && number(tokens[2], v[0]) && number(tokens[3], v[1]) &&
        number(tokens[4], v[2]) && v[0] != 0 && fabsf(v[0]) <= 2 * _2PI && v[1] >= 1000 && v[1] <= MAX_TEST_MS &&
        v[2] >= 0.05f && v[2] <= 5) {
      startTest(Profile::SINE, v[0], 0, v[2], 1, uint32_t(v[1]), 0, 0); return;
    }
    if (!strcmp(p, "SPEED") && count == 4 && number(tokens[2], v[0]) && number(tokens[3], v[1]) && v[0] != 0 &&
        fabsf(v[0]) <= MAX_SPEED_CAP && v[1] >= 1000 && v[1] <= MAX_TEST_MS) {
      startTest(Profile::SPEED, 0, v[0], 1, 1, uint32_t(v[1]), 0, 0); return;
    }
    if (!strcmp(p, "OSC") && count == 5 && number(tokens[2], v[0]) && number(tokens[3], v[1]) &&
        number(tokens[4], v[2]) && v[0] != 0 && fabsf(v[0]) <= 4 * _2PI && v[1] >= 0.2f && v[1] <= S.vellimit &&
        v[2] >= 1 && v[2] <= 50 && oscDurationMs(v[0], v[1], int(v[2])) <= MAX_TEST_MS) {
      if (fabsf(v[0]) + 0.5f > S.guardTravel) { reply("ERR GUARD_TRAVEL_TOO_SMALL_FOR_AMPLITUDE"); return; }
      startTest(Profile::OSC, v[0], v[1], 1, int(v[2]), oscDurationMs(v[0], v[1], int(v[2])), 0, 0); return;
    }
    reply("ERR TEST_ARGUMENTS"); return;
  }
  reply("ERR UNKNOWN_COMMAND_OR_ARGUMENTS");
}

static char rxBuffer[160];
static size_t rxLength = 0;
static bool rxOverflow = false;
static void receiveCommands() {
  for (int budget = 64; budget > 0 && Serial.available(); --budget) {
    const char c = char(Serial.read());
    if (c == '\r') continue;
    if (c == '\n') {
      if (rxOverflow) reply("ERR LINE_TOO_LONG");
      else { rxBuffer[rxLength] = '\0'; command(rxBuffer); }
      rxLength = 0; rxOverflow = false;
      break;
    }
    if (c < 32 || c > 126) continue;
    if (rxLength + 1 >= sizeof(rxBuffer)) rxOverflow = true;
    else if (!rxOverflow) rxBuffer[rxLength++] = c;
  }
}

// --------------------------------------------------------------- lifecycle ---
static void watchdogFeed() {
#ifdef HAVE_WDT
  WDT.refresh();
#endif
}

void setup() {
  pinMode(PIN_EN, OUTPUT);
  digitalWrite(PIN_EN, LOW);  // drivers off before anything else
  Serial.begin(115200);
  const uint32_t t0 = millis();
  while (!Serial && millis() - t0 < 1500) {}

  // DWT cycle counter for sub-microsecond pulse timing; fall back to micros().
  g_cyclesPerUs = SystemCoreClock / 1000000u;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  const uint32_t c0 = DWT->CYCCNT;
  delayMicroseconds(20);
  g_dwtOk = (DWT->CYCCNT - c0) > 200;

  sensor.begin();
  sensor.min_elapsed_time = SENSOR_DT_DEFAULT;
  driver.pwm_frequency = PWM_HZ;
  driver.voltage_power_supply = S.supply;
  driver.voltage_limit = S.supply;
  motor.linkDriver(&driver);
  motor.linkSensor(&sensor);
  motor.torque_controller = TorqueControlType::voltage;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.controller = MotionControlType::angle;
  motor.PID_velocity.P = 0.3f; motor.PID_velocity.I = 5.0f; motor.PID_velocity.D = 0.0f;
  motor.PID_velocity.output_ramp = 1000.0f;
  motor.P_angle.P = 30.0f; motor.P_angle.I = 0.0f; motor.P_angle.D = 0.0f;
  motor.LPF_velocity.Tf = 0.02f;
  applyLimits();
  if (driver.init()) {
      // SimpleFOC's motor.init() raises EN; hold it low through initialization.
    const int physicalEnable = driver.enableA_pin;
    driver.enableA_pin = NOT_SET;
    if (motor.init()) S.hardwareReady = true;
    motor.disable();
    driver.enableA_pin = physicalEnable;
  }
  digitalWrite(PIN_EN, LOW);
  if (!S.hardwareReady) S.fault = Fault::DRIVER;
  S.origin = sensor.getAngle();
  S.lastBeat = millis();
#ifdef HAVE_WDT
  WDT.begin(2000);
#endif
  reply("READY R4_BENCH %d hardware=%d sensor_ok=%d dwt=%d", FIRMWARE_VERSION, S.hardwareReady, !sensor.failed, g_dwtOk);
}

void loop() {
  watchdogFeed();
  const uint32_t started = micros();
  static uint32_t lastThermalUs = started;
  receiveCommands();
  const uint32_t now = millis();
  if (!idle() && now - S.lastBeat > HEARTBEAT_MS) stopMotor(Fault::TIMEOUT);

  if (S.active) {
    motor.loopFOC();
    if (sensor.failed) stopMotor(Fault::SENSOR);
  } else {
    sensor.update();
    S.inactiveVel = dirSign() * motor.LPF_velocity(sensor.getVelocity());
    if (sensor.failed && (cal.running || openSweep.running)) stopMotor(Fault::SENSOR);
  }
  runCalibration();
  runOpenSweep();
  runTest();
  if (S.active) motor.move();

  const uint32_t nowUs = micros();
  // The R4 core's micros() occasionally steps backwards; unsigned subtraction
  // would turn that into a ~4295 s step (and a bogus thermal trip). Use a
  // signed difference and clamp to a sane loop time.
  const int32_t stepUs = int32_t(nowUs - lastThermalUs);
  updateThermal(float(constrain(stepUs, int32_t(0), int32_t(100000))) * 1e-6f);
  lastThermalUs = nowUs;
  emitTelemetry();
  flushReplies();
  loopLastUs = micros() - started;
  if (loopLastUs > loopWorstUs && millis() > 3000) loopWorstUs = loopLastUs;
}
