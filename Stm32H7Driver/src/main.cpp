#include <Arduino.h>
#include <Wire.h>
#include <SimpleFOC.h>
#include <IWatchdog.h>
#include <drivers/hardware_specific/stm32/stm32_timerutils.h>
#include "pinmap.h"
#include "pinconfig.h"
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include "board_config.h"
#include "encoder_policy.h"
#include "trial_policy.h"
#include "stress_policy.h"
#include "open_test_policy.h"

static_assert(STRESS_HIGH_VOLTAGE == CONTINUOUS_VOLTAGE_LIMIT,
              "Untimed TEST profiles must not exceed the continuous ENABLE ceiling");
static_assert(ALIGN_MAX_VOLTAGE <= CONTINUOUS_VOLTAGE_LIMIT && CONTINUOUS_VOLTAGE_LIMIT <= HARD_VOLTAGE_LIMIT,
              "Voltage caps must be ordered");
// ST-LINK VCP is already wired to USART3. Do not attach external TX to PD9.
HardwareSerial console(CONSOLE_RX_PIN, CONSOLE_TX_PIN); // RX, TX
TwoWire encoderBus1(ENCODER_SDA_PINS[0], ENCODER_SCL_PINS[0]); // I2C1
TwoWire encoderBus2(ENCODER_SDA_PINS[1], ENCODER_SCL_PINS[1]); // I2C2
TwoWire encoderBus3(ENCODER_SDA_PINS[2], ENCODER_SCL_PINS[2]); // I2C3

// An explicit AS5600 reader makes I2C errors observable instead of treating
// a stale angle as valid feedback. Sensor handles multi-turn unwrapping.
class CheckedAS5600 : public Sensor {
 public:
  CheckedAS5600(TwoWire& bus, uint32_t sda, uint32_t scl)
      : bus_(bus), sda_(sda), scl_(scl) {}
  bool failed = false;
  bool allowWeak = false;
  uint8_t magneticStatus = 0;
  uint32_t errors = 0;
  uint32_t clockHz = I2C_CLOCK_HZ;
  // Cached by Sensor::getVelocity(); telemetry must not alter estimator timing.
  float cachedVelocity() const { return velocity; }

  void begin() {
    startBus();
    probe();
    Sensor::init();
  }

  bool probe() {
    failed = false;
    uint8_t status = 0;
    if (!readRegisters(0x0B, &status, 1)) return false;
    magneticStatus = status;
    if (!encoderStatusUsable(status, allowWeak)) { failed = true; return false; }
    uint8_t conf[2];
    if (!readRegisters(0x07, conf, 2)) return false;
    // Volatile CONF only: normal power mode, SF=2x for lower sensor latency.
    // Never write the AS5600 OTP/BURN register.
    const uint8_t desiredHigh = (conf[0] & uint8_t(~0x20)) | 0x03;
    const uint8_t desiredLow = conf[1] & uint8_t(~0x03);
    if (conf[0] != desiredHigh || conf[1] != desiredLow) {
      bus_.beginTransmission(0x36);
      bus_.write(0x07); bus_.write(desiredHigh); bus_.write(desiredLow);
      if (bus_.endTransmission() != 0) { failed = true; ++errors; return false; }
    }
    getSensorAngle();
    return !failed;
  }

  bool recover() {
    restartBus();
    return probe();
  }

  // Diagnostic operations require all motors disabled (enforced by commands).
  void restartBus() { bus_.end(); startBus(); }
  bool diagnosticRead(uint8_t reg, uint8_t* data, uint8_t count) {
    return readRegisters(reg, data, count);
  }
  bool respondsAt(uint8_t address) {
    bus_.beginTransmission(address);
    return bus_.endTransmission() == 0;
  }
  int sdaLevel() { return digitalRead(sda_); }
  int sclLevel() { return digitalRead(scl_); }

  // STATUS (0x0B) and RAW ANGLE (0x0C/0x0D) are contiguous: one transaction
  // validates the magnet on every sample instead of a separate periodic poll.
  float getSensorAngle() override {
    uint8_t bytes[3];
    if (readRegisters(0x0B, bytes, 3)) {
      magneticStatus = bytes[0];
      if (!encoderStatusUsable(bytes[0], allowWeak)) {
        failed = true;
      } else {
        const uint16_t raw = ((uint16_t(bytes[1]) << 8) | bytes[2]) & 0x0FFF;
        lastAngle_ = float(raw) * (_2PI / 4096.0f);
      }
    }
    return lastAngle_;
  }

 private:
  TwoWire& bus_;
  uint32_t sda_, scl_;
  float lastAngle_ = 0.0f;
  void startBus() {
    bus_.begin();
    bus_.setClock(clockHz);
    if (USE_INTERNAL_I2C_PULLUPS) {
      // Modify only pull selection after Wire configures alternate-function
      // open-drain mode. INPUT_PULLUP via pinMode would remove the I2C function.
      const uint32_t pins[2] = {sda_, scl_};
      for (uint32_t pinNumber : pins) {
        const PinName pin = digitalPinToPinName(pinNumber);
        pin_PullConfig(get_GPIO_Port(STM_PORT(pin)), STM_LL_GPIO_PIN(pin), GPIO_PULLUP);
      }
    }
  }
  bool readRegisters(uint8_t reg, uint8_t* data, uint8_t count) {
    bus_.beginTransmission(0x36);
    bus_.write(reg);
    if (bus_.endTransmission(false) != 0 ||
        bus_.requestFrom(uint8_t(0x36), count) != count) {
      failed = true;
      ++errors;
      while (bus_.available()) bus_.read();
      return false;
    }
    for (uint8_t i = 0; i < count; ++i) data[i] = bus_.read();
    return true;
  }
};

CheckedAS5600 sensor1(encoderBus1, ENCODER_SDA_PINS[0], ENCODER_SCL_PINS[0]);
CheckedAS5600 sensor2(encoderBus2, ENCODER_SDA_PINS[1], ENCODER_SCL_PINS[1]);
CheckedAS5600 sensor3(encoderBus3, ENCODER_SDA_PINS[2], ENCODER_SCL_PINS[2]);
BLDCDriver3PWM driver1(PWM_PINS[0][0], PWM_PINS[0][1], PWM_PINS[0][2], ENABLE_PINS[0]);
BLDCDriver3PWM driver2(PWM_PINS[1][0], PWM_PINS[1][1], PWM_PINS[1][2], ENABLE_PINS[1]);
BLDCDriver3PWM driver3(PWM_PINS[2][0], PWM_PINS[2][1], PWM_PINS[2][2], ENABLE_PINS[2]);
// 11 is the seller's pole-pair count; CONFIG must explicitly confirm it.
BLDCMotor motor1(11), motor2(11), motor3(11);

enum class Fault : uint8_t { NONE, SENSOR, DRIVER, TIMEOUT, CALIBRATION, ESTOP, TRIAL_LIMIT };
struct Axis {
  BLDCMotor* motor;
  BLDCDriver3PWM* driver;
  CheckedAS5600* sensor;
  bool hardwareReady = false;
  bool configured = false;
  bool calibrated = false;
  bool active = false;
  bool positionMode = true;
  bool weakWarningReported = false;
  Fault fault = Fault::NONE;
  float supply = 0;
  float voltageLimit = 1.0f;
  float alignmentVoltage = 0.7f;
  float velocityLimit = 2.0f;
  float origin = 0;
  float userTarget = 0;
  // Position targets may carry a rate (rad/s): it feeds the velocity loop and
  // extrapolates the target between host updates for a bounded time.
  float ffGain = 1.0f;
  float targetBase = 0, targetRate = 0;
  uint32_t targetStampUs = 0;
  bool fullBus = false;
  float testTravel = 100.0f;
  float testSpeed = 30.0f;
  uint32_t highStoppedAt = 0;
  bool cooling = false;
};
Axis axes[AXES] = {
    {&motor1, &driver1, &sensor1},
    {&motor2, &driver2, &sensor2},
    {&motor3, &driver3, &sensor3}
};

bool estopLatched = false;
uint32_t lastHeartbeat = 0;
uint32_t loopWorstUs = 0;
uint32_t loopLastUs = 0;
uint32_t txDropped = 0;
// Drop whole responses on overflow. Never wait for the host from a control loop.
char txBuffer[4096];
size_t txHead = 0, txTail = 0;

void reply(const char* format, ...) {
  char message[896];
  va_list args;
  va_start(args, format);
  int length = vsnprintf(message, sizeof(message) - 1, format, args);
  va_end(args);
  if (length < 0 || size_t(length) >= sizeof(message) - 1) { ++txDropped; return; }
  message[length++] = '\n';
  const size_t freeBytes = (txTail + sizeof(txBuffer) - txHead - 1) % sizeof(txBuffer);
  if (freeBytes < size_t(length)) { ++txDropped; return; }
  for (int i = 0; i < length; ++i) {
    txBuffer[txHead] = message[i];
    txHead = (txHead + 1) % sizeof(txBuffer);
  }
}

void flushReplies() {
  int capacity = console.availableForWrite();
  if (capacity > 64) capacity = 64;
  while (capacity-- > 0 && txTail != txHead) {
    console.write(uint8_t(txBuffer[txTail]));
    txTail = (txTail + 1) % sizeof(txBuffer);
  }
}

const char* faultName(Fault f) {
  switch (f) {
    case Fault::NONE: return "NONE";
    case Fault::SENSOR: return "SENSOR";
    case Fault::DRIVER: return "DRIVER_INIT";
    case Fault::TIMEOUT: return "COMMAND_TIMEOUT";
    case Fault::CALIBRATION: return "CALIBRATION";
    case Fault::ESTOP: return "ESTOP";
    case Fault::TRIAL_LIMIT: return "TRIAL_LIMIT";
  }
  return "UNKNOWN";
}

// Calibration runs as a state machine, allowing serial ESTOP during alignment.
struct Calibration {
  int axis = -1;
  int stage = 0;
  uint32_t stageStart = 0;
  uint32_t started = 0;
  float startAngle = 0;
  float middleAngle = 0;
};
Calibration cal;
struct PwmTest {
  int axis = -1;
  uint32_t started = 0;
  float originalDriverLimit = 0;
};
PwmTest pwmTest;
struct OpenTest { int axis = -1; uint32_t started = 0; float volts = 0.7f; uint32_t movingMs = 9000; };
OpenTest openTest;
constexpr uint32_t PWM_TEST_DURATION_MS = 15000;
struct Trial {
  int axis = -1;
  bool position = true;
  uint32_t started = 0, duration = 0, overspeedSince = 0;
  float startPosition = 0, amplitude = 0;
  bool hold = false;
};
Trial trial;
struct StressTest {
  int axis = -1;
  StressProfile profile = StressProfile::HOLD;
  uint32_t started = 0, duration = 0, overspeedSince = 0;
  float startPosition = 0, amplitude = 0, frequency = 1;
  bool originalPositionMode = true;
  bool motionGuard = true;
};
StressTest stress;
struct Telemetry {
  int axis = -1;
  uint32_t started = 0, duration = 0, period = 20, last = 0, sequence = 0;
};
Telemetry telemetry;

bool allDisabled() {
  if (cal.axis >= 0 || pwmTest.axis >= 0 || trial.axis >= 0 || openTest.axis >= 0 || stress.axis >= 0) return false;
  for (const auto& a : axes) if (a.active) return false;
  return true;
}

void clearTargetRate(Axis& a) {
  a.targetRate = 0;
  a.motor->feed_forward_velocity = 0;
}

void setTarget(Axis& a, float value, float rate) {
  a.userTarget = a.targetBase = value;
  a.targetRate = a.positionMode ? rate : 0;
  a.targetStampUs = micros();
  a.motor->target = value + (a.positionMode ? a.origin : 0);
  a.motor->feed_forward_velocity = a.ffGain * a.targetRate;
}

// Dead-reckon a rate-carrying position target until the next host update.
// After TARGET_EXTRAPOLATE_MS without one, hold the last extrapolated point.
void extrapolateTarget(Axis& a) {
  if (a.targetRate == 0) return;
  float age = float(micros() - a.targetStampUs) * 1e-6f;
  const bool expired = age >= TARGET_EXTRAPOLATE_MS * 1e-3f;
  if (expired) age = TARGET_EXTRAPOLATE_MS * 1e-3f;
  a.userTarget = a.targetBase + a.targetRate * age;
  a.motor->target = a.userTarget + a.origin;
  if (expired) { a.targetBase = a.userTarget; clearTargetRate(a); }
}

void stopAxis(int i, Fault fault) {
  Axis& a = axes[i];
  a.active = false;
  clearTargetRate(a);
  if (a.hardwareReady) a.motor->disable();
  digitalWrite(ENABLE_PINS[i], LOW);
  if (stress.axis == i) {
    if (a.voltageLimit > STRESS_HIGH_VOLTAGE) { a.highStoppedAt = millis(); a.cooling = true; }
    a.positionMode = stress.originalPositionMode;
    a.motor->controller = a.positionMode ? MotionControlType::angle : MotionControlType::velocity;
    stress.axis = -1;
    a.motor->PID_velocity.reset(); a.motor->P_angle.reset();
    reply("EVENT TEST %d ABORTED", i + 1);
  }
  if (pwmTest.axis == i) {
    a.driver->voltage_limit = pwmTest.originalDriverLimit;
    pwmTest.axis = -1;
  }
  if (openTest.axis == i) { openTest.axis = -1; reply("EVENT OPEN %d ABORTED", i + 1); }
  if (trial.axis == i) {
    trial.axis = -1;
    reply("EVENT %s %d ABORTED", trial.hold ? "HOLD" : "TRIAL", i + 1);
  }
  if (cal.axis == i) {
    a.calibrated = false;
    cal.axis = -1;
  }
  if (fault != Fault::NONE) {
    a.fault = fault;
    if (fault == Fault::SENSOR || fault == Fault::CALIBRATION) a.calibrated = false;
    reply("EVENT FAULT %d %s", i + 1, faultName(fault));
  }
}

void resetControllers(Axis& a) {
  a.motor->PID_velocity.reset();
  a.motor->P_angle.reset();
}

void applyLimits(Axis& a) {
  a.driver->voltage_power_supply = a.supply > 0 ? a.supply : 12.0f;
  // Match the supplied UNO R4 reference's phase-output ceiling and modulation.
  a.driver->voltage_limit = a.driver->voltage_power_supply * (a.fullBus ? 1.0f : 0.5f);
  a.motor->voltage_limit = a.voltageLimit;
  a.motor->voltage_sensor_align = a.alignmentVoltage;
  a.motor->velocity_limit = a.velocityLimit;
  a.motor->PID_velocity.limit = a.voltageLimit;
  a.motor->P_angle.limit = a.velocityLimit;
}

float mechanicalAngle(Axis& a) {
  const float sign = a.calibrated ? float(a.motor->sensor_direction) : 1.0f;
  return sign * a.sensor->getAngle();
}

float position(Axis& a) { return mechanicalAngle(a) - a.origin; }

void startTrial(int i, bool pos, float amplitude, uint32_t duration, bool hold = false) {
  Axis& a = axes[i];
  a.positionMode = pos;
  a.motor->controller = pos ? MotionControlType::angle : MotionControlType::velocity;
  a.sensor->update();
  if (a.sensor->failed) { stopAxis(i, Fault::SENSOR); reply("ERR SENSOR_OR_MAGNET"); return; }
  a.motor->shaft_angle = mechanicalAngle(a);
  a.motor->shaft_velocity = a.motor->shaftVelocity();
  resetControllers(a);
  clearTargetRate(a);
  a.motor->voltage.q = a.motor->voltage.d = 0;
  trial = {i, pos, millis(), duration, 0, position(a), amplitude, hold};
  a.userTarget = pos ? trial.startPosition : 0;
  a.motor->target = pos ? a.userTarget + a.origin : 0;
  lastHeartbeat = millis();
  a.motor->enable(); a.active = true;
  const float zeroLimit = hold ? fabsf(trial.startPosition) + HOLD_MAX_TRAVEL : TRIAL_MAX_FROM_ZERO;
  reply("OK %s %d STARTED mode=%s duration_ms=%lu travel_limit=%.4f zero_limit=%.4f speed_limit=%.2f",
        hold ? "HOLD" : "TRIAL", i + 1, pos ? "POS" : "VEL", (unsigned long)duration,
        guardedTravel(hold), zeroLimit, guardedSpeed(hold));
}

// Runs before FOC each pass: faults and deadlines do not depend on USB logging.
void runTrial() {
  if (trial.axis < 0) return;
  const int i = trial.axis;
  Axis& a = axes[i];
  const uint32_t now = millis(), elapsed = now - trial.started;
  const float pos = position(a), speed = a.motor->shaft_velocity;
  const float travelLimit = guardedTravel(trial.hold), speedLimit = guardedSpeed(trial.hold);
  const float zeroLimit = trial.hold ? fabsf(trial.startPosition) + travelLimit : TRIAL_MAX_FROM_ZERO;
  auto abort = [&](const char* reason, float value) {
    reply("EVENT %s %d LIMIT kind=%s value=%.5f", trial.hold ? "HOLD" : "TRIAL", i + 1, reason, value);
    stopAxis(i, Fault::TRIAL_LIMIT);
  };
  if (!isfinite(pos) || !isfinite(speed) || !isfinite(a.motor->voltage.q)) {
    abort("NONFINITE", 0); return;
  }
  if (fabsf(pos - trial.startPosition) > travelLimit) { abort("TRAVEL", pos - trial.startPosition); return; }
  if (fabsf(pos) > zeroLimit) { abort("ZERO_RANGE", pos); return; }
  if (a.voltageLimit > TRIAL_MAX_VOLTAGE) { abort("VOLTAGE_CONFIG", a.voltageLimit); return; }
  if (fabsf(speed) > speedLimit) {
    if (!trial.overspeedSince) trial.overspeedSince = now;
    if (now - trial.overspeedSince >= TRIAL_SPEED_GRACE_MS) {
      abort("SPEED", speed); return;
    }
  } else trial.overspeedSince = 0;
  if (elapsed >= trial.duration) {
    trial.axis = -1; // Normal completion, not an abort.
    stopAxis(i, Fault::NONE);
    resetControllers(a);
    reply("EVENT %s %d DONE", trial.hold ? "HOLD" : "TRIAL", i + 1); return;
  }
  const float step = trialProfile(trial.position, trial.amplitude, elapsed, trial.duration);
  a.userTarget = trial.position ? trial.startPosition + step : step;
  a.motor->target = trial.position ? a.userTarget + a.origin : a.userTarget;
}

const char* stressName(StressProfile p) {
  switch (p) {
    case StressProfile::SPEED: return "SPEED";
    case StressProfile::REV: return "REV";
    case StressProfile::STEP: return "STEP";
    case StressProfile::SNAP: return "SNAP";
    case StressProfile::SINE: return "SINE";
    case StressProfile::HOLD: return "HOLD";
  }
  return "UNKNOWN";
}

void startStress(int i, StressProfile profile, float amplitude, uint32_t duration, float frequency, bool motionGuard) {
  Axis& a = axes[i];
  a.sensor->update();
  if (a.sensor->failed) { stopAxis(i, Fault::SENSOR); reply("ERR SENSOR_OR_MAGNET"); return; }
  stress = {i, profile, millis(), duration, 0, position(a), amplitude, frequency, a.positionMode, motionGuard};
  const bool pos = stressPosition(profile);
  a.positionMode = pos;
  a.motor->controller = pos ? MotionControlType::angle : MotionControlType::velocity;
  a.motor->shaft_angle = mechanicalAngle(a);
  a.motor->shaft_velocity = a.motor->shaftVelocity();
  resetControllers(a);
  clearTargetRate(a);
  a.motor->voltage.q = a.motor->voltage.d = 0;
  a.userTarget = pos ? stress.startPosition : 0;
  a.motor->target = pos ? a.userTarget + a.origin : 0;
  lastHeartbeat = millis();
  a.motor->enable(); a.active = true;
  if (motionGuard) {
    reply("OK TEST %d STARTED profile=%s duration_ms=%lu start=%.6f travel_limit=%.3f speed_limit=%.3f",
          i + 1, stressName(profile), (unsigned long)duration, stress.startPosition, a.testTravel, a.testSpeed);
  } else {
    reply("OK TEST %d STARTED profile=HOLD duration_ms=%lu start=%.6f motion_guard=OFF",
          i + 1, (unsigned long)duration, stress.startPosition);
  }
}

void runStress() {
  if (stress.axis < 0) return;
  const int i = stress.axis;
  Axis& a = axes[i];
  const uint32_t now = millis(), elapsed = now - stress.started;
  const float travel = position(a) - stress.startPosition, speed = a.motor->shaft_velocity;
  auto abort = [&](const char* reason, float value) {
    reply("EVENT TEST %d LIMIT kind=%s value=%.6f", i + 1, reason, value);
    stopAxis(i, Fault::TRIAL_LIMIT);
  };
  if (!isfinite(travel) || !isfinite(speed) || !isfinite(a.motor->voltage.q)) { abort("NONFINITE", 0); return; }
  if (stress.motionGuard) {
    if (fabsf(travel) > a.testTravel) { abort("TRAVEL", travel); return; }
    if (fabsf(speed) > a.testSpeed) {
      if (!stress.overspeedSince) stress.overspeedSince = now;
      if (now - stress.overspeedSince >= 20) { abort("SPEED", speed); return; }
    } else stress.overspeedSince = 0;
  }
  if (elapsed >= stress.duration) {
    const bool original = stress.originalPositionMode;
    stress.axis = -1;
    if (a.voltageLimit > STRESS_HIGH_VOLTAGE) { a.highStoppedAt = now; a.cooling = true; }
    stopAxis(i, Fault::NONE);
    a.positionMode = original;
    a.motor->controller = original ? MotionControlType::angle : MotionControlType::velocity;
    resetControllers(a);
    reply("EVENT TEST %d DONE", i + 1); return;
  }
  const float offset = stressTarget(stress.profile, stress.amplitude, elapsed, stress.duration, stress.frequency);
  a.userTarget = stressPosition(stress.profile) ? stress.startPosition + offset : offset;
  a.motor->target = stressPosition(stress.profile) ? a.userTarget + a.origin : a.userTarget;
  a.motor->feed_forward_velocity = stressPosition(stress.profile) ?
      a.ffGain * stressRate(stress.profile, stress.amplitude, elapsed, stress.duration, stress.frequency) : 0;
}

void emitTelemetry() {
  if (telemetry.axis < 0) return;
  const uint32_t now = millis();
  if (now - telemetry.started >= telemetry.duration) {
    const int i = telemetry.axis;
    telemetry.axis = -1;
    reply("EVENT STREAM %d DONE", i + 1); return;
  }
  if (now - telemetry.last < telemetry.period) return;
  telemetry.last = now;
  Axis& a = axes[telemetry.axis];
  const float sign = a.calibrated ? float(a.motor->sensor_direction) : 1.0f;
  reply("DATA %d %lu %lu %.6f %.5f %.5f %.6f %.5f %d %u %lu %lu %lu %d",
        telemetry.axis + 1, (unsigned long)telemetry.sequence++, (unsigned long)now,
        position(a), sign * a.sensor->cachedVelocity(), a.motor->shaft_velocity,
        a.userTarget, a.active ? a.motor->voltage.q : 0.0f, a.active,
        unsigned(a.sensor->magneticStatus), (unsigned long)a.sensor->errors,
        (unsigned long)loopLastUs, (unsigned long)txDropped, !a.sensor->failed);
}

void status(int i) {
  Axis& a = axes[i];
  reply("STATUS %d configured=%d calibrated=%d enabled=%d pwm_test=%d mode=%s fault=%s "
        "pos=%.6f vel=%.6f target=%.6f supply=%.3f poles=%d "
        "vlim=%.3f vellim=%.3f align=%.3f sensor_ok=%d weak=%d allow_weak=%d mag=0x%02X i2c_errors=%lu "
        "velpid=%.6f,%.6f,%.6f,%.6f pospid=%.6f,%.6f,%.6f,%.6f "
        "filter=%.6f loop_us=%lu worst_us=%lu tx_dropped=%lu power=%s test_travel=%.3f test_speed=%.3f "
        "ff_gain=%.3f i2c_hz=%lu",
        i + 1, a.configured, a.calibrated, a.active, pwmTest.axis == i,
        a.positionMode ? "POS" : "VEL", faultName(a.fault), position(a),
        // Cached: calling getVelocity() here would shift the estimator window.
        a.sensor->cachedVelocity() * (a.calibrated ? float(a.motor->sensor_direction) : 1.0f),
        a.userTarget, a.supply, a.motor->pole_pairs,
        a.voltageLimit, a.velocityLimit, a.alignmentVoltage,
        !a.sensor->failed, !!(a.sensor->magneticStatus & 0x10), a.sensor->allowWeak,
        a.sensor->magneticStatus, (unsigned long)a.sensor->errors,
        a.motor->PID_velocity.P, a.motor->PID_velocity.I, a.motor->PID_velocity.D,
        a.motor->PID_velocity.output_ramp,
        a.motor->P_angle.P, a.motor->P_angle.I, a.motor->P_angle.D,
        a.motor->P_angle.output_ramp, a.motor->LPF_velocity.Tf,
        (unsigned long)loopLastUs, (unsigned long)loopWorstUs, (unsigned long)txDropped,
        a.fullBus ? "FULL" : "HALF", a.testTravel, a.testSpeed,
        a.ffGain, (unsigned long)a.sensor->clockHz);
}

// Compact all-axis feedback for a tracking host; STATUS is ~600 bytes per axis.
void positions() {
  reply("POS %.6f %.6f %.6f %.5f %.5f %.5f %d%d%d %s %s %s",
        position(axes[0]), position(axes[1]), position(axes[2]),
        axes[0].motor->shaft_velocity, axes[1].motor->shaft_velocity, axes[2].motor->shaft_velocity,
        axes[0].active, axes[1].active, axes[2].active,
        faultName(axes[0].fault), faultName(axes[1].fault), faultName(axes[2].fault));
}

void startPwmTest(int i) {
  Axis& a = axes[i];
  // Passive logic-output test. EN stays low throughout. Disconnect the Mini's
  // external motor power before using this command to measure signal wiring.
  stopAxis(i, Fault::NONE);
  digitalWrite(ENABLE_PINS[i], LOW);
  const float supply = a.driver->voltage_power_supply;
  pwmTest = {i, millis(), a.driver->voltage_limit};
  // Passive logic test needs the full duty range; restore the drive limit on
  // every stop path. Physical EN remains low throughout this test.
  a.driver->voltage_limit = supply;
  a.driver->setPwm(0.25f * supply, 0.50f * supply, 0.75f * supply);
  reply("OK PWMTEST %d STARTED seconds=15 enable=0 duties=0.25,0.50,0.75 "
        "expected_logic_average_V=0.825,1.650,2.475", i + 1);
}

void finishPwmTestIfExpired() {
  if (pwmTest.axis < 0 || millis() - pwmTest.started < PWM_TEST_DURATION_MS) return;
  const int i = pwmTest.axis;
  stopAxis(i, Fault::NONE);
  reply("EVENT PWMTEST %d DONE", i + 1);
}

void diagnoseEncoder(int i) {
  Axis& a = axes[i];
  a.sensor->restartBus();
  reply("DIAG %d bus_hz=%lu internal_pullups=%d sda_idle=%d scl_idle=%d ack_0x36=%d",
        i + 1, (unsigned long)a.sensor->clockHz, USE_INTERNAL_I2C_PULLUPS,
        a.sensor->sdaLevel(), a.sensor->sclLevel(), a.sensor->respondsAt(0x36));
  for (int sample = 0; sample < 3; ++sample) {
    uint8_t angle[3] = {}, field[3] = {}, conf[2] = {};
    bool angleOk = a.sensor->diagnosticRead(0x0B, angle, 3);
    bool fieldOk = a.sensor->diagnosticRead(0x1A, field, 3);
    bool confOk = a.sensor->diagnosticRead(0x07, conf, 2);
    if (!angleOk || !fieldOk || !confOk) {
      reply("DIAG %d sample=%d READ_ERROR angle_ok=%d field_ok=%d conf_ok=%d",
            i + 1, sample + 1, angleOk, fieldOk, confOk);
    } else {
      a.sensor->magneticStatus = angle[0];
      if (!encoderStatusUsable(angle[0], a.sensor->allowWeak)) a.sensor->failed = true;
      reply("DIAG %d sample=%d status=0x%02X detected=%d weak=%d strong=%d "
            "other_bits=0x%02X raw=%u raw_msb=0x%02X agc=%u magnitude=%u conf=0x%02X%02X",
            i + 1, sample + 1, angle[0], !!(angle[0] & 0x20), !!(angle[0] & 0x10),
            !!(angle[0] & 0x08), angle[0] & 0xC7,
            ((unsigned(angle[1]) << 8) | angle[2]) & 0x0FFF, angle[1], field[0],
            ((unsigned(field[1]) << 8) | field[2]) & 0x0FFF, conf[0], conf[1]);
    }
  }
  if (a.sensor->failed) { a.fault = Fault::SENSOR; a.calibrated = false; }
  reply("OK DIAG %d", i + 1);
}

void scanEncoderBus(int i) {
  Axis& a = axes[i];
  a.sensor->restartBus();
  int found = 0;
  // Include 0x06 because some alternative motor-encoder ICs use that address.
  for (uint8_t address = 0x06; address <= 0x77; ++address) {
    IWatchdog.reload();
    if (a.sensor->respondsAt(address)) {
      ++found;
      reply("SCAN %d address=0x%02X", i + 1, address);
    }
  }
  reply("OK SCAN %d found=%d sda_idle=%d scl_idle=%d", i + 1, found,
        a.sensor->sdaLevel(), a.sensor->sclLevel());
}

// H753ZI bank 2, sector 7. Append one H7 flashword per explicit save.
constexpr uintptr_t CAL_FLASH_START = 0x081E0000;
constexpr uintptr_t CAL_FLASH_END = 0x08200000;
constexpr uint32_t CAL_MAGIC = 0x43414C31;
struct alignas(32) SavedCalibration {
  uint32_t magic, axis, poles;
  int32_t direction;
  float zero;
  uint32_t reserved[2], checksum;
};
static_assert(sizeof(SavedCalibration) == 32, "H753 flashword size");

uint32_t calibrationChecksum(const SavedCalibration& record) {
  const auto* bytes = reinterpret_cast<const uint8_t*>(&record);
  uint32_t hash = 2166136261u;
  for (size_t i = 0; i < 28; ++i) hash = (hash ^ bytes[i]) * 16777619u;
  return hash;
}

uintptr_t findCalibration(int axis, SavedCalibration& latest) {
  latest = {};
  for (uintptr_t addr = CAL_FLASH_START; addr < CAL_FLASH_END; addr += sizeof(latest)) {
    SavedCalibration record;
    memcpy(&record, reinterpret_cast<const void*>(addr), sizeof(record));
    const auto* bytes = reinterpret_cast<const uint8_t*>(&record);
    bool blank = true;
    for (size_t i = 0; i < sizeof(record); ++i) blank &= bytes[i] == 0xff;
    if (blank) return addr;
    if (record.magic == CAL_MAGIC && record.axis == uint32_t(axis) &&
        record.checksum == calibrationChecksum(record)) latest = record;
  }
  return CAL_FLASH_END;
}

void startCalibration(int i) {
  Axis& a = axes[i];
  a.calibrated = false;
  a.sensor->update();
  if (a.sensor->failed) { stopAxis(i, Fault::SENSOR); reply("ERR SENSOR_OR_MAGNET"); return; }
  a.motor->sensor_direction = Direction::UNKNOWN;
  a.motor->zero_electric_angle = NOT_SET;
  a.motor->enable();
  cal = {i, 0, millis(), millis(), 0, 0};
  a.motor->setPhaseVoltage(a.alignmentVoltage, 0, _3PI_2);
  reply("OK CAL %d STARTED", i + 1);
}

void runCalibration() {
  if (cal.axis < 0) return;
  const int i = cal.axis;
  Axis& a = axes[i];
  const uint32_t now = millis();
  if (a.sensor->failed) { stopAxis(i, Fault::SENSOR); return; }
  if (now - cal.started > 6000) { stopAxis(i, Fault::CALIBRATION); return; }
  const uint32_t elapsed = now - cal.stageStart;
  auto next = [&]() { ++cal.stage; cal.stageStart = now; };
  switch (cal.stage) {
    case 0: // Settle at a known electrical angle.
      if (elapsed >= 700) { cal.startAngle = a.sensor->getAngle(); next(); }
      break;
    case 1: // Sweep one electrical revolution forward over one second.
      a.motor->setPhaseVoltage(a.alignmentVoltage, 0,
          _3PI_2 + _2PI * fminf(float(elapsed) / 1000.0f, 1.0f));
      if (elapsed >= 1000) next();
      break;
    case 2:
      if (elapsed >= 300) { cal.middleAngle = a.sensor->getAngle(); next(); }
      break;
    case 3: // Return to the starting electrical angle.
      a.motor->setPhaseVoltage(a.alignmentVoltage, 0,
          _3PI_2 + _2PI * (1.0f - fminf(float(elapsed) / 1000.0f, 1.0f)));
      if (elapsed >= 1000) next();
      break;
    case 4:
      if (elapsed >= 700) {
        const float forward = cal.middleAngle - cal.startAngle;
        const float backward = cal.middleAngle - a.sensor->getAngle();
        const float expected = _2PI / a.motor->pole_pairs;
        // Both sweeps must agree in direction and be consistent with the pole count.
        if (forward * backward <= 0 || fabsf(fabsf(forward) - expected) > expected * 0.25f ||
            fabsf(fabsf(backward) - expected) > expected * 0.25f) {
          reply("EVENT CAL %d BAD_SWEEP forward=%.6f backward=%.6f expected=%.6f",
                i + 1, forward, backward, expected);
          stopAxis(i, Fault::CALIBRATION);
          return;
        }
        a.motor->sensor_direction = forward > 0 ? Direction::CW : Direction::CCW;
        a.motor->zero_electric_angle = _normalizeAngle(
            float(a.motor->sensor_direction) * a.motor->pole_pairs * a.sensor->getMechanicalAngle());
        // With direction and offset supplied, initFOC skips its blocking sweeps.
        if (!a.motor->initFOC() || a.sensor->failed) {
          stopAxis(i, a.sensor->failed ? Fault::SENSOR : Fault::CALIBRATION);
          return;
        }
        a.calibrated = true;
        a.origin = mechanicalAngle(a);
        a.userTarget = 0;
        a.motor->target = a.positionMode ? a.origin : 0;
        a.motor->disable();
        cal.axis = -1;
        reply("EVENT CAL %d DONE direction=%d zero_electric=%.6f", i + 1,
              int(a.motor->sensor_direction), a.motor->zero_electric_angle);
      }
      break;
  }
}

bool number(const char* token, float& value) {
  char* end = nullptr;
  value = strtof(token, &end);
  return end != token && *end == '\0' && isfinite(value);
}

bool integer(const char* token, int minimum, int maximum, int& value) {
  char* end = nullptr;
  long result = strtol(token, &end, 10);
  if (end == token || *end != '\0' || result < minimum || result > maximum) return false;
  value = int(result);
  return true;
}

void command(char* line) {
  char* tokens[10];
  int count = 0;
  char* state = nullptr;
  for (char* t = strtok_r(line, " \t", &state); t; t = strtok_r(nullptr, " \t", &state)) {
    if (count == 10) { reply("ERR TOO_MANY_ARGUMENTS"); return; }
    tokens[count++] = t;
  }
  if (!count) return;
  const char* cmd = tokens[0];
  if (!strcmp(cmd, "PING") && count == 1) {
    lastHeartbeat = millis(); reply("PONG"); return;
  }
  if (!strcmp(cmd, "INFO") && count == 1) {
    reply("INFO THREE_AXIS_FOC version=12 continuous_voltage=%.2f feed_forward=1 target_extrapolate_ms=%lu targets_skip=1 pos_query=1 i2c_hz_cmd=1 max_trial_ms=5000 hold_max_ms=30000 hold_travel_deg=30 hold_speed_abort=5 trial_voltage_cap=%.2f telemetry_max_hz=50 modulation=SVPWM default_driver_fraction=0.5 open_max_V=1.5 open_default_ms=10000 open_speed_max=2.0 stress=1 max_voltage=%.2f max_reference_speed=%.2f high_voltage=%.2f high_max_ms=%lu cooldown_ms=%lu hold_motion_guard_optout=1 saved_calibration=1",
          CONTINUOUS_VOLTAGE_LIMIT, (unsigned long)TARGET_EXTRAPOLATE_MS, TRIAL_MAX_VOLTAGE, HARD_VOLTAGE_LIMIT, HARD_VELOCITY_LIMIT, STRESS_HIGH_VOLTAGE,
          (unsigned long)STRESS_HIGH_MAX_MS, (unsigned long)STRESS_COOLDOWN_MS); return;
  }
  if (!strcmp(cmd, "HELP") && count == 1) {
    reply("HELP PING | STATUS [axis] | CONFIG axis supply_V pole_pairs | "
          "LIMIT axis phase_V velocity_rad_s align_V | PID axis POS|VEL P I D ramp | "
          "FILTER axis seconds | MODE axis POS|VEL | CAL axis | ENABLE axis | "
          "DISABLE axis | ZERO axis | TARGET axis value | TARGETS value1 value2 value3 | "
          "CLEAR axis | DIAG axis | SCAN axis | PWMTEST axis | "
          "ALLOWWEAK axis ON|OFF | STREAM axis hz duration_ms | STREAM OFF | "
          "TRIAL axis POS|VEL amplitude duration_ms | SENSOR_DT axis seconds | INFO | ESTOP | CLEARSTOP");
    reply("HELP OPEN axis [volts [rad_s]]: 0.3..1.5 V, speed 0.5..2 rad/s, no encoder/PID | HOLD axis duration_ms: fixed position 500..30000 ms");
    reply("HELP POWER axis HALF|FULL | GUARD axis travel_rad measured_speed_rad_s | TEST axis SPEED|REV|STEP|SNAP|SINE|HOLD amplitude duration_ms [frequency_hz]");
    reply("HELP TEST axis HOLD 0 duration_ms NO_MOTION_GUARD : timed hold without travel or speed trip at <=%.0f V",
          CONTINUOUS_VOLTAGE_LIMIT);
    reply("HELP PWMHZ 1 [24000|25000|32000] : read or change axis 1 PWM carrier while all axes are disabled");
    reply("HELP TARGET axis pos [rate_rad_s] | TARGETS p1 p2 p3 [r1 r2 r3] ('-' skips an axis) | POS | "
          "FFGAIN axis 0..1.5 | I2CHZ axis [100000|400000|1000000]"); return;
  }
  if (!strcmp(cmd, "ESTOP") && count == 1) {
    estopLatched = true;
    for (int i = 0; i < AXES; ++i) stopAxis(i, Fault::ESTOP);
    reply("OK ESTOP"); return;
  }
  if (!strcmp(cmd, "STREAM") && count == 2 && !strcmp(tokens[1], "OFF")) {
    telemetry.axis = -1; reply("OK STREAM OFF"); return;
  }
  if (!strcmp(cmd, "CLEARSTOP") && count == 1) {
    if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
    estopLatched = false;
    for (auto& a : axes) if (a.fault == Fault::ESTOP) {
      a.fault = !a.hardwareReady ? Fault::DRIVER :
          (a.sensor->failed ? Fault::SENSOR : Fault::NONE);
    }
    reply("OK CLEARSTOP"); return;
  }
  if (!strcmp(cmd, "STATUS") && count == 1) {
    for (int i = 0; i < AXES; ++i) status(i);
    return;
  }
  if (!strcmp(cmd, "POS") && count == 1) { positions(); return; }
  if (!strcmp(cmd, "TARGETS") && (count == 4 || count == 7)) {
    // '-' leaves an axis untouched, so a two-axis gimbal needs no third motor.
    float values[AXES], rates[AXES] = {};
    bool use[AXES], any = false;
    for (int i = 0; i < AXES; ++i) {
      use[i] = strcmp(tokens[i + 1], "-") != 0;
      any |= use[i];
      const bool rateValid = count == 4 || (!use[i] && !strcmp(tokens[i + 4], "-")) ||
          (use[i] && number(tokens[i + 4], rates[i]) &&
           (axes[i].positionMode ? fabsf(rates[i]) <= axes[i].velocityLimit : rates[i] == 0));
      if (!rateValid || (use[i] && (!number(tokens[i + 1], values[i]) || !axes[i].active ||
          fabsf(values[i]) > (axes[i].positionMode ? 1000.0f : axes[i].velocityLimit)))) {
        reply("ERR TARGETS_REQUIRE_ENABLED_AXES_AND_VALID_VALUES"); return;
      }
    }
    if (!any) { reply("ERR TARGETS_REQUIRE_ENABLED_AXES_AND_VALID_VALUES"); return; }
    // Validate the entire message before committing any axis.
    for (int i = 0; i < AXES; ++i) if (use[i]) setTarget(axes[i], values[i], rates[i]);
    lastHeartbeat = millis(); reply("OK TARGETS"); return;
  }
  int id = 0;
  if (count < 2 || !integer(tokens[1], 1, AXES, id)) { reply("ERR COMMAND_OR_AXIS"); return; }
  const int i = id - 1;
  Axis& a = axes[i];
  if (stress.axis >= 0 && strcmp(cmd, "DISABLE") && strcmp(cmd, "STATUS") && strcmp(cmd, "STREAM")) {
    reply("ERR TEST_ACTIVE"); return;
  }
  if (!strcmp(cmd, "PWMHZ") && (count == 2 || count == 3)) {
    if (id != 1) { reply("ERR PWMHZ_AXIS_1_ONLY"); return; }
    if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
    if (!a.hardwareReady) { reply("ERR DRIVER_NOT_INITIALIZED"); return; }
    auto* pwm = static_cast<STM32DriverParams*>(a.driver->params);
    auto* timer = pwm->timers_handle[0];
    if (!timer || timer->Instance != TIM1 || pwm->num_timers != 1 ||
        pwm->timers_handle[1] != timer || pwm->timers_handle[2] != timer) {
      reply("ERR PWMHZ_REQUIRES_SHARED_TIM1"); return;
    }
    if (count == 3) {
      int hz = 0;
      if (!integer(tokens[2], 24000, 32000, hz) ||
          (hz != 24000 && hz != 25000 && hz != 32000)) {
        reply("ERR PWMHZ_24000_25000_OR_32000"); return;
      }
      if (hz != pwm->pwm_frequency) {
        // A prescaler/top change applies to the whole timer. Verify no
        // other axis uses it before changing the carrier.
        for (int other = 1; other < AXES; ++other) {
          if (!axes[other].hardwareReady) continue;
          const auto* otherPwm = static_cast<const STM32DriverParams*>(axes[other].driver->params);
          for (int phase = 0; phase < 3; ++phase) {
            if (otherPwm->timers_handle[phase] == timer) {
              reply("ERR PWMHZ_TIMER_SHARED_WITH_OTHER_AXIS"); return;
            }
          }
        }
        stopAxis(i, Fault::NONE);
        stm32_pauseTimer(timer);
        stm32_setClockAndARR(timer, uint32_t(hz));
        stm32_resumeTimer(timer);
        pwm->pwm_frequency = hz;
        a.driver->pwm_frequency = hz;
        a.calibrated = false;
      }
    }
    reply("OK PWMHZ 1 requested_hz=%ld timer_clock_hz=%lu psc=%lu arr=%lu",
          pwm->pwm_frequency, (unsigned long)stm32_getTimerClockFreq(timer),
          (unsigned long)timer->Instance->PSC, (unsigned long)timer->Instance->ARR);
    return;
  }
  if (!strcmp(cmd, "POWER") && count == 3) {
    if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
    if (strcmp(tokens[2], "HALF") && strcmp(tokens[2], "FULL")) { reply("ERR POWER_HALF_OR_FULL"); return; }
    const bool full = !strcmp(tokens[2], "FULL");
    const float supply = a.supply > 0 ? a.supply : 12.0f;
    if (a.voltageLimit > supply * (full ? 1.0f : 0.5f) * INV_SQRT_3) {
      reply("ERR LOWER_LIMIT_BEFORE_POWER_CHANGE"); return;
    }
    if (a.fullBus != full) a.calibrated = false;
    a.fullBus = full; applyLimits(a);
    reply("OK POWER %d %s", id, tokens[2]); return;
  }
  if (!strcmp(cmd, "GUARD") && count == 4) {
    float travel = 0, speed = 0;
    if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
    if (!number(tokens[2], travel) || !number(tokens[3], speed) ||
        travel <= 0 || travel > STRESS_MAX_TRAVEL || speed <= 0 || speed > STRESS_MAX_ABORT_SPEED) {
      reply("ERR GUARD_RANGE"); return;
    }
    a.testTravel = travel; a.testSpeed = speed;
    reply("OK GUARD %d travel_rad=%.3f measured_speed_rad_s=%.3f", id, travel, speed); return;
  }
  if (!strcmp(cmd, "TEST") && (count == 5 || count == 6)) {
    StressProfile profile = StressProfile::HOLD;
    bool found = false;
    for (int p = 0; p <= int(StressProfile::HOLD); ++p) {
      if (!strcmp(tokens[2], stressName(StressProfile(p)))) { profile = StressProfile(p); found = true; break; }
    }
    float amplitude = 0, frequency = 1; int duration = 0;
    const bool noMotionGuard = count == 6 && !strcmp(tokens[5], "NO_MOTION_GUARD");
    if (noMotionGuard && (profile != StressProfile::HOLD || !found || a.voltageLimit > CONTINUOUS_VOLTAGE_LIMIT)) {
      reply("ERR NO_MOTION_GUARD_REQUIRES_HOLD_AT_MOST_%.0fV", CONTINUOUS_VOLTAGE_LIMIT); return;
    }
    if (!found || !number(tokens[3], amplitude) || !integer(tokens[4], 500, 30000, duration) ||
        (count == 6 && !noMotionGuard && !number(tokens[5], frequency)) ||
        !stressValid(profile, amplitude, duration, frequency, a.voltageLimit, a.velocityLimit) ||
        (stressPosition(profile) && fabsf(amplitude) > a.testTravel)) {
      reply("ERR TEST_RANGE_HIGH_VOLTAGE_MAX_2000MS"); return;
    }
    if (!allDisabled() || estopLatched || a.fault != Fault::NONE ||
        !a.hardwareReady || !a.configured || !a.calibrated) {
      reply("ERR DISABLE_CONFIG_CALIBRATE_CLEAR_FIRST"); return;
    }
    if (a.cooling && millis() - a.highStoppedAt < STRESS_COOLDOWN_MS) { reply("ERR TEST_COOLDOWN_5000MS"); return; }
    if (!a.sensor->probe()) { stopAxis(i, Fault::SENSOR); reply("ERR SENSOR_OR_MAGNET"); return; }
    startStress(i, profile, amplitude, uint32_t(duration), frequency, !noMotionGuard); return;
  }
  if (!strcmp(cmd, "OPEN") && count >= 2 && count <= 4) {
    float volts = 0.7f;
    float speed = OPEN_TURN_RAD / 9.0f;
    if ((count >= 3 && !number(tokens[2], volts)) || !openVoltageValid(volts, a.voltageLimit)) {
      reply("ERR OPEN_VOLTAGE_0.3_TO_1.5_WITHIN_LIMIT"); return;
    }
    if ((count == 4 && !number(tokens[3], speed)) || !openSpeedValid(speed)) {
      reply("ERR OPEN_SPEED_0.5_TO_2_RAD_S"); return;
    }
    if (!allDisabled() || estopLatched || !a.hardwareReady || !a.configured) {
      reply("ERR OPEN_REQUIRES_DISABLED_CLEARSTOP_CONFIG"); return;
    }
    // One commanded mechanical revolution; no encoder or PID feedback.
    a.calibrated = false;
    openTest = {i, millis(), volts, uint32_t(OPEN_TURN_RAD / speed * 1000.0f + 0.5f)};
    lastHeartbeat = millis();
    a.motor->enable();
    a.motor->setPhaseVoltage(volts, 0, _3PI_2);
    reply("OK OPEN %d STARTED duration_ms=%lu volts=%.3f commanded_turns=1 speed_rad_s=%.3f",
          id, (unsigned long)(1000 + openTest.movingMs), volts, speed);
    return;
  }
  if (openTest.axis >= 0 && strcmp(cmd, "DISABLE") && strcmp(cmd, "STATUS")) {
    reply("ERR OPEN_ACTIVE"); return;
  }
  if (!strcmp(cmd, "STREAM") && count == 4) {
    int hz = 0, duration = 0;
    if (!integer(tokens[2], 10, 50, hz) || !integer(tokens[3], 100, 35000, duration)) {
      reply("ERR STREAM_RANGE"); return;
    }
    telemetry = {i, millis(), uint32_t(duration), uint32_t(1000 / hz), millis(), 0};
    reply("OK STREAM %d STARTED hz=%d duration_ms=%d", id, hz, duration); return;
  }
  if ((!strcmp(cmd, "TRIAL") && count == 5) || (!strcmp(cmd, "HOLD") && count == 3)) {
    const bool hold = !strcmp(cmd, "HOLD");
    float amplitude = 0; int duration = 0;
    const bool pos = hold || !strcmp(tokens[2], "POS");
    const bool valid = hold ? (integer(tokens[2], 500, HOLD_MAX_DURATION_MS, duration) && holdRequestValid(duration)) :
        ((pos || !strcmp(tokens[2], "VEL")) && number(tokens[3], amplitude) &&
         integer(tokens[4], 500, TRIAL_MAX_DURATION_MS, duration) && trialRequestValid(pos, amplitude, duration));
    if (!valid) {
      reply("ERR TRIAL_RANGE"); return;
    }
    if (!allDisabled() || estopLatched || a.fault != Fault::NONE ||
        !a.hardwareReady || !a.configured || !a.calibrated) {
      reply("ERR DISABLE_CONFIG_CALIBRATE_CLEAR_FIRST"); return;
    }
    if (a.voltageLimit > TRIAL_MAX_VOLTAGE || a.velocityLimit > 0.5f ||
        fabsf(position(a)) > 0.15f || a.sensor->failed) {
      reply("ERR TRIAL_REQUIRES_VLIM_%.2f_VELLIM_0.5_START_WITHIN_0.15", TRIAL_MAX_VOLTAGE); return;
    }
    if (!a.sensor->probe()) { stopAxis(i, Fault::SENSOR); reply("ERR SENSOR_OR_MAGNET"); return; }
    startTrial(i, pos, amplitude, uint32_t(duration), hold); return;
  }
  // Freeze control/settings during a trial. Only stop, heartbeat, status and
  // telemetry commands may intervene; no host can remove the trial's bounds.
  if (trial.axis >= 0 && strcmp(cmd, "DISABLE") && strcmp(cmd, "STATUS")) {
    reply("ERR TRIAL_ACTIVE"); return;
  }
  if (!strcmp(cmd, "STATUS") && count == 2) { status(i); return; }
  if (!strcmp(cmd, "PWMTEST") && count == 2) {
    if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
    if (estopLatched) { reply("ERR CLEARSTOP_FIRST"); return; }
    if (!a.hardwareReady) { reply("ERR DRIVER_NOT_INITIALIZED"); return; }
    startPwmTest(i); return;
  }
  if (!strcmp(cmd, "ALLOWWEAK") && count == 3) {
    if (a.active || cal.axis >= 0 || pwmTest.axis >= 0) { reply("ERR DISABLE_FIRST"); return; }
    if (strcmp(tokens[2], "ON") && strcmp(tokens[2], "OFF")) {
      reply("ERR ALLOWWEAK_EXPECT_ON_OR_OFF"); return;
    }
    const bool allow = !strcmp(tokens[2], "ON");
    if (a.sensor->allowWeak != allow) a.calibrated = false;
    a.sensor->allowWeak = allow;
    a.weakWarningReported = false;
    if (!encoderStatusUsable(a.sensor->magneticStatus, allow)) {
      a.sensor->failed = true; a.fault = Fault::SENSOR;
    }
    // A prior fault stays latched until CLEAR validates a fresh sensor read.
    reply("OK ALLOWWEAK %d %s", id, tokens[2]); return;
  }
  if (!strcmp(cmd, "DIAG") && count == 2) {
    if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
    diagnoseEncoder(i); return;
  }
  if (!strcmp(cmd, "I2CHZ") && (count == 2 || count == 3)) {
    if (count == 3) {
      int hz = 0;
      if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
      if (!integer(tokens[2], 100000, 1000000, hz) || (hz != 100000 && hz != 400000 && hz != 1000000)) {
        reply("ERR I2CHZ_100000_400000_OR_1000000"); return;
      }
      a.sensor->clockHz = uint32_t(hz);
      // Restart at the new clock and require a clean probe; calibration is
      // unaffected because the encoder reading itself does not change.
      if (!a.sensor->recover()) { a.fault = Fault::SENSOR; a.calibrated = false; }
    }
    reply("OK I2CHZ %d hz=%lu sensor_ok=%d i2c_errors=%lu", id, (unsigned long)a.sensor->clockHz,
          !a.sensor->failed, (unsigned long)a.sensor->errors); return;
  }
  if (!strcmp(cmd, "FFGAIN") && count == 3) {
    float gain = 0;
    if (!number(tokens[2], gain) || gain < 0 || gain > 1.5f) { reply("ERR FFGAIN_RANGE_0_TO_1.5"); return; }
    a.ffGain = gain;
    a.motor->feed_forward_velocity = gain * a.targetRate;
    reply("OK FFGAIN %d %.3f", id, gain); return;
  }
  if (!strcmp(cmd, "SCAN") && count == 2) {
    if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
    scanEncoderBus(i); return;
  }
  if (!strcmp(cmd, "DISABLE") && count == 2) {
    stopAxis(i, Fault::NONE); reply("OK DISABLE %d", id); return;
  }
  if (!strcmp(cmd, "SENSOR_DT") && count == 3) {
    float dt = 0;
    if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
    if (!number(tokens[2], dt) || dt < 0.0001f || dt > 0.01f) {
      reply("ERR SENSOR_DT_RANGE"); return;
    }
    a.sensor->min_elapsed_time = dt;
    reply("OK SENSOR_DT %d seconds=%.6f", id, dt); return;
  }
  if (!strcmp(cmd, "CLEAR") && count == 2) {
    if (a.active || cal.axis >= 0 || pwmTest.axis >= 0 || estopLatched) { reply("ERR DISABLE_AND_CLEARSTOP_FIRST"); return; }
    if (!a.hardwareReady) { reply("ERR HARDWARE_INIT_REQUIRES_REBOOT"); return; }
    if (!a.sensor->recover()) {
      a.fault = Fault::SENSOR; a.calibrated = false;
      reply("ERR SENSOR_OR_MAGNET"); return;
    }
    a.sensor->update();
    if (a.sensor->failed) {
      a.fault = Fault::SENSOR; a.calibrated = false;
      reply("ERR SENSOR_OR_MAGNET"); return;
    }
    a.fault = Fault::NONE;
    reply("OK CLEAR %d", id); return;
  }
  if (!strcmp(cmd, "CONFIG") && count == 4) {
    float supply = 0; int poles = 0;
    if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
    if (!number(tokens[2], supply) || supply < 8 || supply > 30 ||
        !integer(tokens[3], 1, 64, poles)) { reply("ERR CONFIG_RANGE"); return; }
    if (a.voltageLimit > supply * (a.fullBus ? 1.0f : 0.5f) * INV_SQRT_3) {
      reply("ERR LOWER_LIMIT_BEFORE_SUPPLY_CHANGE"); return;
    }
    a.supply = supply; a.motor->pole_pairs = poles;
    a.configured = true; a.calibrated = false;
    applyLimits(a);
    reply("OK CONFIG %d", id); return;
  }
  if (!strcmp(cmd, "LIMIT") && count == 5) {
    float voltage = 0, velocity = 0, align = 0;
    if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
    if (!number(tokens[2], voltage) || !number(tokens[3], velocity) || !number(tokens[4], align) ||
        voltage <= 0 || voltage > HARD_VOLTAGE_LIMIT || velocity <= 0 || velocity > HARD_VELOCITY_LIMIT ||
        align <= 0 || align > voltage || align > ALIGN_MAX_VOLTAGE ||
        voltage > a.driver->voltage_limit * INV_SQRT_3) { reply("ERR LIMIT_RANGE_OR_PWM_HEADROOM"); return; }
    if (a.alignmentVoltage != align) a.calibrated = false;
    a.voltageLimit = voltage; a.velocityLimit = velocity; a.alignmentVoltage = align;
    applyLimits(a); resetControllers(a);
    reply("OK LIMIT %d", id); return;
  }
  if (!strcmp(cmd, "PID") && count == 7) {
    float p = 0, integral = 0, d = 0, ramp = 0;
    const bool pos = !strcmp(tokens[2], "POS"), vel = !strcmp(tokens[2], "VEL");
    if ((!pos && !vel) || !number(tokens[3], p) || !number(tokens[4], integral) ||
        !number(tokens[5], d) || !number(tokens[6], ramp) || p < 0 || p > 10000 ||
        integral < 0 || integral > 10000 || d < 0 || d > 10000 || ramp < 0 || ramp > 100000) {
      reply("ERR PID_RANGE"); return;
    }
    if (cal.axis >= 0) { reply("ERR CALIBRATING"); return; }
    PIDController& pid = pos ? a.motor->P_angle : a.motor->PID_velocity;
    pid.P = p; pid.I = integral; pid.D = d; pid.output_ramp = ramp; pid.reset();
    reply("OK PID %d %s", id, tokens[2]); return;
  }
  if (!strcmp(cmd, "FILTER") && count == 3) {
    float tf = 0;
    if (!number(tokens[2], tf) || tf < 0 || tf > 1) { reply("ERR FILTER_RANGE"); return; }
    a.motor->LPF_velocity.Tf = tf; reply("OK FILTER %d", id); return;
  }
  if (!strcmp(cmd, "MODE") && count == 3) {
    if (a.active || cal.axis >= 0 || pwmTest.axis >= 0) { reply("ERR DISABLE_FIRST"); return; }
    if (strcmp(tokens[2], "POS") && strcmp(tokens[2], "VEL")) { reply("ERR MODE"); return; }
    a.positionMode = !strcmp(tokens[2], "POS");
    a.motor->controller = a.positionMode ? MotionControlType::angle : MotionControlType::velocity;
    resetControllers(a);
    reply("OK MODE %d", id); return;
  }
  if (count == 2 && (!strcmp(cmd, "SAVE_CAL") || !strcmp(cmd, "LOAD_CAL"))) {
    if (!allDisabled() || !a.hardwareReady || !a.configured || a.fault != Fault::NONE) {
      reply("ERR DISABLE_CONFIG_CLEAR_FIRST"); return;
    }
    SavedCalibration saved;
    const uintptr_t next = findCalibration(id, saved);
    if (!strcmp(cmd, "SAVE_CAL")) {
      if (!a.calibrated) { reply("ERR CALIBRATE_FIRST"); return; }
      SavedCalibration record = {CAL_MAGIC, uint32_t(id), uint32_t(a.motor->pole_pairs),
                                 int32_t(a.motor->sensor_direction), a.motor->zero_electric_angle, {}, 0};
      record.checksum = calibrationChecksum(record);
      if (memcmp(&record, &saved, sizeof(record)) != 0) {
        if (next == CAL_FLASH_END) { reply("ERR CAL_STORAGE_FULL"); return; }
        if (HAL_FLASH_Unlock() != HAL_OK) { reply("ERR CAL_FLASH_WRITE"); return; }
        const auto result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, next,
                                               reinterpret_cast<uintptr_t>(&record));
        HAL_FLASH_Lock();
        SCB_InvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(next), sizeof(record));
        if (result != HAL_OK || memcmp(&record, reinterpret_cast<const void*>(next), sizeof(record))) {
          reply("ERR CAL_FLASH_WRITE"); return;
        }
      }
      reply("OK SAVE_CAL %d", id); return;
    }
    if (saved.magic != CAL_MAGIC || saved.poles != uint32_t(a.motor->pole_pairs) ||
        (saved.direction != 1 && saved.direction != -1) ||
        !isfinite(saved.zero) || saved.zero < 0 || saved.zero >= _2PI) {
      reply("ERR NO_SAVED_CAL"); return;
    }
    if (!a.sensor->probe()) { stopAxis(i, Fault::SENSOR); reply("ERR SENSOR_OR_MAGNET"); return; }
    a.sensor->update();
    if (a.sensor->failed) { stopAxis(i, Fault::SENSOR); reply("ERR SENSOR_OR_MAGNET"); return; }
    a.motor->sensor_direction = static_cast<Direction>(saved.direction);
    a.motor->zero_electric_angle = saved.zero;
    a.calibrated = true;
    a.origin = mechanicalAngle(a);
    resetControllers(a);
    reply("OK LOAD_CAL %d", id); return;
  }
  if (!strcmp(cmd, "CAL") && count == 2) {
    if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
    if (estopLatched || a.fault != Fault::NONE || !a.hardwareReady || !a.configured) {
      reply("ERR CONFIG_AND_CLEAR_FAULT_FIRST"); return;
    }
    if (!a.sensor->probe()) { stopAxis(i, Fault::SENSOR); reply("ERR SENSOR_OR_MAGNET"); return; }
    startCalibration(i); return;
  }
  if (!strcmp(cmd, "ENABLE") && count == 2) {
    if (a.voltageLimit > CONTINUOUS_VOLTAGE_LIMIT) { reply("ERR HIGH_VOLTAGE_REQUIRES_TIMED_TEST"); return; }
    if (estopLatched || cal.axis >= 0 || pwmTest.axis >= 0 || a.fault != Fault::NONE || !a.calibrated || !a.configured) {
      reply("ERR CONFIG_CALIBRATE_CLEAR_FAULT_FIRST"); return;
    }
    if (!a.sensor->probe()) { stopAxis(i, Fault::SENSOR); reply("ERR SENSOR_OR_MAGNET"); return; }
    a.sensor->update();
    if (a.sensor->failed) { stopAxis(i, Fault::SENSOR); reply("ERR SENSOR_OR_MAGNET"); return; }
    // Every enable starts holding the measured angle, or at zero velocity.
    setTarget(a, a.positionMode ? position(a) : 0, 0);
    resetControllers(a);
    a.motor->voltage.q = 0; a.motor->voltage.d = 0;
    a.motor->enable(); a.active = true;
    lastHeartbeat = millis(); reply("OK ENABLE %d", id); return;
  }
  if (!strcmp(cmd, "ZERO") && count == 2) {
    if (a.active || cal.axis >= 0 || pwmTest.axis >= 0 || a.sensor->failed) { reply("ERR DISABLE_AND_CHECK_SENSOR_FIRST"); return; }
    a.sensor->update();
    if (a.sensor->failed) { reply("ERR SENSOR_OR_MAGNET"); return; }
    a.origin = mechanicalAngle(a);
    setTarget(a, 0, 0);
    resetControllers(a); reply("OK ZERO %d", id); return;
  }
  if (!strcmp(cmd, "TARGET") && (count == 3 || count == 4)) {
    float value = 0, rate = 0;
    if (!a.active) { reply("ERR ENABLE_FIRST"); return; }
    if (!number(tokens[2], value) || fabsf(value) > (a.positionMode ? 1000.0f : a.velocityLimit) ||
        (count == 4 && (!a.positionMode || !number(tokens[3], rate) || fabsf(rate) > a.velocityLimit))) {
      reply("ERR TARGET_RANGE"); return;
    }
    setTarget(a, value, rate);
    lastHeartbeat = millis(); reply("OK TARGET %d", id); return;
  }
  reply("ERR UNKNOWN_COMMAND_OR_ARGUMENTS");
}

char rxBuffer[192];
size_t rxLength = 0;
bool rxOverflow = false;
bool rxInvalidCharacter = false;
void receiveCommands() {
  // At most 48 bytes and one command per pass; an incomplete line never blocks FOC.
  for (int budget = 48; budget > 0 && console.available(); --budget) {
    const char c = char(console.read());
    if (c == '\r') continue;
    if (c == '\n') {
      if (rxOverflow) reply("ERR LINE_TOO_LONG");
      else if (rxInvalidCharacter) reply("ERR INVALID_CHARACTER");
      else { rxBuffer[rxLength] = '\0'; command(rxBuffer); }
      rxLength = 0; rxOverflow = false; rxInvalidCharacter = false;
      break;
    }
    if (c < 32 || c > 126) { rxInvalidCharacter = true; continue; }
    if (rxLength + 1 >= sizeof(rxBuffer)) rxOverflow = true;
    else if (!rxOverflow) rxBuffer[rxLength++] = c;
  }
}

void setup() {
  for (int i = 0; i < AXES; ++i) {
    // Drive low before configuring any timers. Add physical EN pull-downs too.
    digitalWrite(ENABLE_PINS[i], LOW); pinMode(ENABLE_PINS[i], OUTPUT);
  }
  console.begin(CONSOLE_BAUD);
  for (int i = 0; i < AXES; ++i) {
    Axis& a = axes[i];
    a.sensor->begin();
    a.driver->pwm_frequency = PWM_FREQUENCY_HZ[i];
    a.driver->voltage_power_supply = 12.0f;
    a.driver->voltage_limit = 12.0f;
    a.motor->linkDriver(a.driver);
    a.motor->linkSensor(a.sensor);
    a.motor->torque_controller = TorqueControlType::voltage;
    a.motor->foc_modulation = FOCModulationType::SpaceVectorPWM;
    a.motor->controller = MotionControlType::angle;
    a.motor->PID_velocity.P = 0.2f;
    a.motor->PID_velocity.I = 0.0f;
    a.motor->PID_velocity.D = 0.0f;
    a.motor->PID_velocity.output_ramp = 50.0f;
    a.motor->P_angle.P = 2.0f;
    a.motor->P_angle.I = 0.0f;
    a.motor->P_angle.D = 0.0f;
    a.motor->P_angle.output_ramp = 0.0f;
    a.motor->LPF_velocity.Tf = 0.02f;
    applyLimits(a);
    if (a.driver->init()) {
      // SimpleFOC init() normally raises EN briefly. Keep physical EN held low
      // through boot initialization; only CAL/ENABLE may energize a motor.
      const int physicalEnable = a.driver->enableA_pin;
      a.driver->enableA_pin = NOT_SET;
      if (a.motor->init()) a.hardwareReady = true;
      a.motor->disable();
      a.driver->enableA_pin = physicalEnable;
    }
    digitalWrite(ENABLE_PINS[i], LOW);
    if (!a.hardwareReady) a.fault = Fault::DRIVER;
    else if (a.sensor->failed) a.fault = Fault::SENSOR;
    a.origin = a.sensor->getAngle();
  }
  lastHeartbeat = millis();
  // A stalled main loop must not leave hardware PWM applying a frozen vector.
  // Physical EN pull-downs keep drivers off during the resulting reset.
  IWatchdog.begin(1000000); // microseconds; enabled after blocking boot setup
  reply("READY THREE_AXIS_FOC 12 baud=115200 units=rad,rad/s timeout_ms=1000 "
        "volatile_settings=1 i2c_hz=%lu internal_pullups=%d",
        (unsigned long)I2C_CLOCK_HZ, USE_INTERNAL_I2C_PULLUPS);
}

void loop() {
  IWatchdog.reload();
  const uint32_t started = micros();
  receiveCommands();
  const uint32_t now = millis();
  // Hold-to-run watchdog: a timeout disables; later PING never re-enables.
  if (now - lastHeartbeat > COMMAND_TIMEOUT_MS) {
    for (int i = 0; i < AXES; ++i) if (axes[i].active) stopAxis(i, Fault::TIMEOUT);
    if (cal.axis >= 0) stopAxis(cal.axis, Fault::TIMEOUT);
    if (openTest.axis >= 0) stopAxis(openTest.axis, Fault::TIMEOUT);
  }
  if (openTest.axis >= 0) {
    const int i = openTest.axis;
    const uint32_t elapsed = millis() - openTest.started;
    if (elapsed >= 1000 + openTest.movingMs) {
      openTest.axis = -1;
      stopAxis(i, Fault::NONE);
      reply("EVENT OPEN %d DONE", i + 1);
    } else {
      const float angle = _normalizeAngle(_3PI_2 + openDisplacement(elapsed, openTest.movingMs) * axes[i].motor->pole_pairs);
      axes[i].motor->setPhaseVoltage(openTest.volts, 0, angle);
    }
  }
  runTrial();
  runStress();
  for (int i = 0; i < AXES; ++i) {
    Axis& a = axes[i];
    // Stop polling a failed bus until explicit CLEAR. This keeps a disconnected
    // encoder's repeated I2C timeouts out of the other axes' control loops.
    if (a.sensor->failed && !a.active && cal.axis != i) continue;
    if (a.active) {
      a.motor->loopFOC(); // Updates the encoder before commutation.
    } else {
      a.sensor->update(); // Also keep disabled axes' multi-turn counts current.
      a.motor->shaft_angle = mechanicalAngle(a);
      // UNKNOWN direction is numerically zero in SimpleFOC. Before calibration
      // still report a real filtered velocity, using the raw encoder sign.
      const float sign = a.calibrated ? float(a.motor->sensor_direction) : 1.0f;
      a.motor->shaft_velocity = sign * a.motor->LPF_velocity(a.sensor->getVelocity());
    }
    const bool weakAccepted = !a.sensor->failed && a.sensor->allowWeak &&
        (a.sensor->magneticStatus & 0x10);
    if (weakAccepted && !a.weakWarningReported) {
      reply("EVENT WARNING %d WEAK_FIELD_ACCEPTED", i + 1);
      a.weakWarningReported = true;
    } else if (!weakAccepted) {
      a.weakWarningReported = false;
    }
    if (a.sensor->failed && (a.active || cal.axis == i)) {
      stopAxis(i, Fault::SENSOR);
    } else if (a.active) {
      extrapolateTarget(a);
      a.motor->move();
    }
  }
  runCalibration();
  finishPwmTestIfExpired();
  emitTelemetry();
  flushReplies();
  loopLastUs = micros() - started;
  if (loopLastUs > loopWorstUs) loopWorstUs = loopLastUs;
}
