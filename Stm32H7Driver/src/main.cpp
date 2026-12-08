#include <Arduino.h>
#include <Wire.h>
#include <SimpleFOC.h>
#if defined(ARDUINO_ARCH_STM32)
#include <IWatchdog.h>
#include <drivers/hardware_specific/stm32/stm32_timerutils.h>
#include "pinmap.h"
#include "pinconfig.h"
#else
#include <EEPROM.h>
#endif
#if defined(__IMXRT1062__)
#include <drivers/hardware_specific/teensy/teensy_mcu.h>
#endif
#include <math.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include "board_config.h"
#include "encoder_policy.h"
#include "trial_policy.h"
#include "stress_policy.h"
#include "open_test_policy.h"
#include "tone_policy.h"

constexpr bool capsOrdered(int i) {
  return AXIS_ALIGN_V[i] <= AXIS_CONTINUOUS_V[i] && AXIS_CONTINUOUS_V[i] <= AXIS_BURST_V[i];
}
static_assert(capsOrdered(0) && capsOrdered(1) && capsOrdered(2), "Voltage caps must be ordered per axis");
#if defined(ARDUINO_ARCH_STM32)
// ST-LINK VCP is already wired to USART3. Do not attach external TX to PD9.
HardwareSerial console(CONSOLE_RX_PIN, CONSOLE_TX_PIN); // RX, TX
TwoWire encoderBus1(ENCODER_SDA_PINS[0], ENCODER_SCL_PINS[0]); // I2C1
TwoWire encoderBus2(ENCODER_SDA_PINS[1], ENCODER_SCL_PINS[1]); // I2C2
TwoWire encoderBus3(ENCODER_SDA_PINS[2], ENCODER_SCL_PINS[2]); // I2C3

void watchdogBegin() { IWatchdog.begin(1000000); } // microseconds
void watchdogFeed() { IWatchdog.reload(); }
#else
// Teensy 4.1: native USB serial (the baud rate is ignored) and the fixed-pin
// LPI2C peripherals, which configure their own 22 kohm pull-ups.
usb_serial_class& console = Serial;
// Each axis gets the fixed-pin bus its SDA pin belongs to.
TwoWire& wireFor(int sda) { return sda == 17 ? Wire1 : sda == 25 ? Wire2 : Wire; }
TwoWire& encoderBus1 = wireFor(ENCODER_SDA_PINS[0]); // Wire 18/19, Wire1 17/16, Wire2 25/24
TwoWire& encoderBus2 = wireFor(ENCODER_SDA_PINS[1]);
TwoWire& encoderBus3 = wireFor(ENCODER_SDA_PINS[2]);

// WDOG1 times out after (WT + 1) * 0.5 s and resets the chip; WT = 1 is 1 s.
void watchdogBegin() {
  CCM_CCGR3 |= CCM_CCGR3_WDOG1(CCM_CCGR_ON);
  WDOG1_WMCR = 0; // disable the separate 16 s power-down counter
  // SRS and WDA are active-low: writing 0 asserts a software reset / WDOG_B
  // immediately, so both must be written as 1.
  WDOG1_WCR = WDOG_WCR_WT(1) | WDOG_WCR_WDE | WDOG_WCR_SRE | WDOG_WCR_SRS | WDOG_WCR_WDA;
}
void watchdogFeed() { WDOG1_WSR = 0x5555; WDOG1_WSR = 0xAAAA; }
#endif

void reply(const char* format, ...);
class CheckedAS5600;

// Per-axis encoder readers. Each validates every sample and latches `failed`
// rather than passing a stale angle to FOC. Sensor handles multi-turn unwrapping.
class CheckedEncoder : public Sensor {
 public:
  bool failed = false;
  bool allowWeak = false;
  uint8_t magneticStatus = 0; // AS5600 STATUS layout: MD 0x20, ML 0x10, MH 0x08
  uint32_t errors = 0;
  // Missed-sample bookkeeping (AS5600 only): samples skipped and bridged by
  // extrapolation, reads rejected as implausible, the longest gap since the
  // last CLEAR, and bus clears.
  uint32_t misses = 0, rejects = 0, gapMaxUs = 0, busResets = 0;
  // Cached by Sensor::getVelocity(); telemetry must not alter estimator timing.
  float cachedVelocity() const { return velocity; }
  virtual void begin() = 0;
  virtual bool probe() = 0;   // fresh validity check; clears `failed` when usable
  virtual bool recover() = 0; // restart the interface, then probe
  virtual const char* kind() const = 0;
  virtual CheckedAS5600* i2c() { return nullptr; }
  virtual uint32_t busHz() const { return 0; }
  virtual void reportDiagnostics(int axis) = 0;
};

#if defined(__IMXRT1062__)
constexpr uint32_t i2cGlitchFilterCycles(uint32_t hz) { return hz > 400000 ? 4 : 15; }
// The LPI2C peripheral behind each Teensy 4.0/4.1 Wire object.
IMXRT_LPI2C_t* lpi2cFor(TwoWire& bus) {
  return &bus == &Wire ? &IMXRT_LPI2C1 : &bus == &Wire1 ? &IMXRT_LPI2C3 : &IMXRT_LPI2C4;
}
#endif

// An explicit AS5600 reader makes I2C errors observable. Single bad samples
// are bridged by extrapolation (encoder_policy.h); only a gap longer than
// AS5600_MAX_GAP_US fails the sensor.
class CheckedAS5600 : public CheckedEncoder {
 public:
  CheckedAS5600(TwoWire& bus, uint32_t sda, uint32_t scl)
      : bus_(bus), sda_(sda), scl_(scl) {}
  uint32_t clockHz = I2C_CLOCK_HZ;
  bool crossCheck = false;  // RAW ANGLE vs ANGLE on every sample (set by probe)
  const char* kind() const override { return "AS5600_I2C"; }
  CheckedAS5600* i2c() override { return this; }
  uint32_t busHz() const override { return clockHz; }
  void reportDiagnostics(int axis) override;

  void begin() override {
    startBus();
    probe();
    Sensor::init();
  }

  // Strict: a fresh read must succeed (no extrapolation from older samples).
  bool probe() override {
    failed = false;
    haveGood_ = false; haveCandidate_ = false;
    uint8_t status = 0;
    if (!readRegisters(0x0B, &status, 1)) { failed = true; return false; }
    magneticStatus = status;
    if (!encoderStatusUsable(status, allowWeak)) { failed = true; return false; }
    uint8_t conf[2];
    if (!readRegisters(0x07, conf, 2)) { failed = true; return false; }
    // Volatile CONF only: normal power mode, SF=2x for lower sensor latency.
    // Never write the AS5600 OTP/BURN register.
    const uint8_t desiredHigh = (conf[0] & uint8_t(~0x20)) | 0x03;
    const uint8_t desiredLow = conf[1] & uint8_t(~0x03);
    if (conf[0] != desiredHigh || conf[1] != desiredLow) {
      bus_.beginTransmission(0x36);
      bus_.write(0x07); bus_.write(desiredHigh); bus_.write(desiredLow);
      if (bus_.endTransmission() != 0) { failed = true; ++errors; return false; }
    }
    // Compare the two angle copies on every sample if ANGLE is unscaled.
    uint8_t copies[5];
    if (!readRegisters(0x0B, copies, 5)) { failed = true; return false; }
    crossCheck = as5600CopyGap(copies[1], copies[2], copies[3], copies[4]) <= AS5600_COPY_TOLERANCE;
    getSensorAngle();
    return !failed;
  }

  bool recover() override {
    gapMaxUs = 0;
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

  // STATUS (0x0B), RAW ANGLE (0x0C/0x0D) and ANGLE (0x0E/0x0F) are
  // contiguous: one transaction validates the magnet on every sample, and
  // the two angle copies must agree (encoder_policy.h).
  float getSensorAngle() override {
    const uint32_t now = micros();
    const uint32_t gap = now - goodUs_;
    uint8_t bytes[5];
    if (busReady() && readRegisters(0x0B, bytes, 5)) {
      lastRawStatus_ = bytes[0];
      if (as5600FloatingHigh(bytes[1], bytes[2], bytes[3], bytes[4]) ||
          (crossCheck && as5600CopyGap(bytes[1], bytes[2], bytes[3], bytes[4]) > AS5600_COPY_TOLERANCE)) {
        ++rejects; return bridge(gap);
      }
      if (encoderStatusUsable(bytes[0], allowWeak)) {
        const uint16_t raw = ((uint16_t(bytes[1]) << 8) | bytes[2]) & 0x0FFF;
        const float angle = float(raw) * (_2PI / 4096.0f);
        if (haveGood_ && gap <= AS5600_MAX_GAP_US &&
            fabsf(wrapPi(angle - predict(gap))) > as5600JumpLimit(gap * 1e-6f)) {
          // Implausible: corrupt, unless AS5600_CONFIRM_READS reads in a row
          // agree with it.
          const bool agrees = haveCandidate_ &&
              fabsf(wrapPi(angle - candidate_)) <= as5600JumpLimit((now - candidateUs_) * 1e-6f);
          candidateCount_ = agrees ? candidateCount_ + 1 : 1;
          candidate_ = angle; candidateUs_ = now; haveCandidate_ = true;
          if (candidateCount_ < AS5600_CONFIRM_READS) { ++rejects; return bridge(gap); }
        }
        haveCandidate_ = false;
        magneticStatus = bytes[0];
        goodAngle_ = angle; goodUs_ = now; haveGood_ = true;
        lastAngle_ = angle;
        return lastAngle_;
      }
    }
    return bridge(gap);
  }

 private:
  TwoWire& bus_;
  uint32_t sda_, scl_;
#if defined(__IMXRT1062__)
  IMXRT_LPI2C_t* port_ = lpi2cFor(bus_);
#endif
  float lastAngle_ = 0.0f;
  float goodAngle_ = 0.0f, candidate_ = 0.0f;
  uint32_t goodUs_ = 0, candidateUs_ = 0;
  bool haveGood_ = false, haveCandidate_ = false;
  uint8_t candidateCount_ = 0;
  uint8_t lastRawStatus_ = 0;

  // Extrapolate with Sensor's own velocity: it spans SENSOR_DT (5 ms), so a
  // single bad sample barely moves it.
  float predict(uint32_t gap) const {
    const float v = constrain(velocity, -AS5600_MAX_SPEED, AS5600_MAX_SPEED);
    return goodAngle_ + v * (gap * 1e-6f);
  }

  // No usable sample this time: extrapolate, or fail once the gap is too long.
  float bridge(uint32_t gap) {
    ++misses;
    if (!haveGood_ || gap > AS5600_MAX_GAP_US) {
      failed = true;
      if (!encoderStatusUsable(lastRawStatus_, allowWeak)) magneticStatus = lastRawStatus_;
      return lastAngle_;
    }
    if (gap > gapMaxUs) gapMaxUs = gap;
    float angle = predict(gap);
    angle -= _2PI * floorf(angle / _2PI);
    lastAngle_ = angle;
    return lastAngle_;
  }

  // A glitch can leave the AS5600 mid-byte, holding SDA low. The Wire library
  // would then wait 16 ms for the bus; skip samples instead, and clear the
  // bus if it stays busy. After any (re)start the LPI2C reports busy until it
  // has seen ~150-250 us of idle lines, so only a longer busy spell counts.
  bool busReady() {
    const uint32_t now = micros();
    if (clearPending_) { clearPending_ = false; clearBus(); busySince_ = now; busySeen_ = true; return false; }
#if defined(__IMXRT1062__)
    const uint32_t msr = port_->MSR;
    if ((msr & LPI2C_MSR_BBF) && !(msr & LPI2C_MSR_MBF)) {
      if (!busySeen_) { busySeen_ = true; busySince_ = now; }
      else if (now - busySince_ > AS5600_BUSY_CLEAR_US) { clearBus(); busySince_ = micros(); }
      return false;
    }
#endif
    busySeen_ = false;
    return true;
  }
  uint32_t busySince_ = 0;
  bool busySeen_ = false;

  // Clock out a stuck byte (up to 9 SCL pulses), send a STOP, then restart
  // the peripheral. About 120 us.
  void clearBus() {
    ++busResets;
    bus_.end();
    // Emulated open drain: released = input with pull-up, low = driven low.
    auto line = [](uint32_t pin, bool high) {
      if (high) { pinMode(pin, INPUT_PULLUP); } else { pinMode(pin, OUTPUT); digitalWrite(pin, LOW); }
      delayMicroseconds(5);
    };
    line(sda_, true); line(scl_, true);
    for (int k = 0; k < 9 && !digitalRead(sda_); ++k) { line(scl_, false); line(scl_, true); }
    line(sda_, false); line(sda_, true); // STOP: SDA rises while SCL is high
    startBus();
  }

  void startBus() {
    bus_.begin();
    bus_.setClock(clockHz);
#if defined(__IMXRT1062__)
    // Flag SCL or SDA held low after AS5600_PIN_LOW_TIMEOUT_US (Wire sets
    // 15 ms, SCL only). Configuration registers need the master disabled.
    const uint32_t ticksPerUs = clockHz < 400000 ? 12 : 24; // 24 MHz, prescale 1 / 0
    port_->MCR = 0;
    port_->MCFGR1 |= LPI2C_MCFGR1_TIMECFG;
    port_->MCFGR3 = LPI2C_MCFGR3_PINLOW(AS5600_PIN_LOW_TIMEOUT_US * ticksPerUs / 256 + 1);
    // Glitch filters at their maximum (15 functional-clock cycles = 625 ns,
    // not prescaled): the 25 kHz motor PWM rings on the long axis 3 bus.
    // Wire sets only 1-5 cycles. The filter must stay under the SCL high
    // time (~1.1 us at 400 kHz, ~0.4 us at 1 MHz).
    const uint32_t filter = i2cGlitchFilterCycles(clockHz);
    port_->MCFGR2 = (port_->MCFGR2 & ~(LPI2C_MCFGR2_FILTSDA(15) | LPI2C_MCFGR2_FILTSCL(15))) |
        LPI2C_MCFGR2_FILTSDA(filter) | LPI2C_MCFGR2_FILTSCL(filter);
    port_->MCR = LPI2C_MCR_MEN;
#endif
#if defined(ARDUINO_ARCH_STM32)
    if (USE_INTERNAL_I2C_PULLUPS) {
      // Modify only pull selection after Wire configures alternate-function
      // open-drain mode. INPUT_PULLUP via pinMode would remove the I2C function.
      const uint32_t pins[2] = {sda_, scl_};
      for (uint32_t pinNumber : pins) {
        const PinName pin = digitalPinToPinName(pinNumber);
        pin_PullConfig(get_GPIO_Port(STM_PORT(pin)), STM_LL_GPIO_PIN(pin), GPIO_PULLUP);
      }
    }
#endif
  }

  // Counts failures; the caller decides whether one is fatal.
  bool readRegisters(uint8_t reg, uint8_t* data, uint8_t count) {
    bus_.beginTransmission(0x36);
    bus_.write(reg);
    if (bus_.endTransmission(false) != 0 ||
        bus_.requestFrom(uint8_t(0x36), count) != count) {
      ++errors;
      clearPending_ = true;
      while (bus_.available()) bus_.read();
      return false;
    }
    for (uint8_t i = 0; i < count; ++i) data[i] = bus_.read();
    return true;
  }
  bool clearPending_ = false;
};

// AS5048 PWM output (3-lead red/black/white cable). Each ~1 kHz frame is 4119
// encoder clocks: 12 init high + 4 error_n + 4095 data + 8 exit low, so the
// angle in counts is high/period * 4119 - 16. Each rising edge is timestamped
// with the time of the falling edge before it, independent of loop timing:
// STM32 uses a 32-bit timer's input capture, Teensy 4 a pin-change interrupt
// read against the 600 MHz cycle counter. Angles are up to one frame old.
class CheckedPwmEncoder : public CheckedEncoder {
 public:
  CheckedPwmEncoder(int pin, int slot) : pin_(pin), slot_(slot) {}
  const char* kind() const override { return "AS5048_PWM"; }
  void reportDiagnostics(int axis) override;

  void begin() override {
#if defined(ARDUINO_ARCH_STM32)
    const PinName name = digitalPinToPinName(pin_);
    auto* instance = static_cast<TIM_TypeDef*>(pinmap_peripheral(name, PinMap_TIM));
    if (instance && IS_TIM_32B_COUNTER_INSTANCE(instance)) {
      const uint32_t channel = STM_PIN_CHANNEL(pinmap_function(name, PinMap_TIM));
      const uint32_t highChannel = channel == 1 ? 2 : 1;
      timer_ = new HardwareTimer(instance);
      timer_->setMode(channel, TIMER_INPUT_FREQ_DUTY_MEASUREMENT, pin_);
      timer_->setPrescaleFactor(1);
      timer_->setOverflow(0xFFFFFFFF);
      instance->ARR = 0xFFFFFFFF; // full 2^32 wrap so timestamp differences stay exact
      // STM32duino leaves the counter free running (no reset on the rising
      // edge), so the capture registers hold absolute timestamps.
      timer_->attachInterrupt(channel, [this, channel, highChannel] {
        onRise(timer_->getCaptureCompare(channel), timer_->getCaptureCompare(highChannel));
      });
      timer_->resume();
      clockHz_ = timer_->getTimerClkFreq();
      ready_ = true;
    }
#else
    // Pull-down: an unplugged encoder must read as missing, not as a floating
    // input whose noise floods this interrupt (that starved USB on first boot).
    pinMode(pin_, INPUT_PULLDOWN);
    inputReg_ = portInputRegister(pin_);
    inputMask_ = digitalPinToBitMask(pin_);
    clockHz_ = F_CPU_ACTUAL;
    slots_[slot_] = this;
    static void (*const isrs[AXES])() = {isr<0>, isr<1>, isr<2>};
    attachInterrupt(digitalPinToInterrupt(pin_), isrs[slot_], CHANGE);
    // Ahead of USB so edge timestamps carry little interrupt latency.
    NVIC_SET_PRIORITY(IRQ_GPIO6789, 32);
    ready_ = true;
#endif
    probe();
    Sensor::init();
  }

  bool probe() override {
    failed = false;
    const uint32_t before = frames_, start = millis();
    while (ready_ && frames_ == before && millis() - start < 5) {}
    if (!ready_ || frames_ == before) { markLost(); return false; }
    getSensorAngle();
    return !failed;
  }

  bool recover() override { return probe(); }

  // Stamp the sample with its capture time so velocity uses true frame spacing.
  void update() override {
    Sensor::update();
    angle_prev_ts = long(sampleUs_);
  }

  float getSensorAngle() override {
    noInterrupts();
    const uint32_t frames = frames_, at = frameUs_;
    const float counts = counts_;
    interrupts();
    if (!frames || micros() - at > STALE_US) { markLost(); return lastAngle_; }
    magneticStatus = 0x20; // signal present; PWM carries no field-strength flags
    lastAngle_ = constrain(counts, 0.0f, 4095.0f) * (_2PI / 4096.0f);
    sampleUs_ = at;
    return lastAngle_;
  }

 private:
  static constexpr uint32_t STALE_US = 5000; // five missed ~1 ms frames
  int pin_, slot_;
  bool ready_ = false;
  uint32_t clockHz_ = 0;
  volatile uint32_t frames_ = 0, badFrames_ = 0, frameUs_ = 0, periodTicks_ = 0, highTicks_ = 0;
  volatile float counts_ = 0;
  volatile uint32_t badPeriod_ = 0, badHigh_ = 0; // last rejected frame, for DIAG
  uint32_t lastRise_ = 0;
  bool haveRise_ = false;
  uint32_t sampleUs_ = 0;
  float lastAngle_ = 0.0f;
#if defined(ARDUINO_ARCH_STM32)
  HardwareTimer* timer_ = nullptr;
#else
  volatile uint32_t* inputReg_ = nullptr;
  uint32_t inputMask_ = 0;
  volatile uint32_t lastFall_ = 0;
  static CheckedPwmEncoder* slots_[AXES];
  template <int K> static void isr() {
    CheckedPwmEncoder* e = slots_[K];
    const uint32_t now = ARM_DWT_CYCCNT;
    if (*e->inputReg_ & e->inputMask_) e->onRise(now, e->lastFall_);
    else e->lastFall_ = now;
  }
#endif

  void markLost() {
    if (!failed) ++errors;
    failed = true;
    magneticStatus = 0;
  }

  // period = rise - previous rise, high = fall - previous rise (wrap-safe).
  void onRise(uint32_t rise, uint32_t fall) {
    const uint32_t period = rise - lastRise_, high = fall - lastRise_;
    lastRise_ = rise;
    if (!haveRise_) { haveRise_ = true; return; }
    const float counts = period && high < period ? float(high) * 4119.0f / float(period) - 16.0f : -100.0f;
    // Accept 0.5-2 ms frames whose high time lies in the data window; error
    // frames (error_n low) and noise are counted and skipped.
    if (period < clockHz_ / 2000 || period > clockHz_ / 500 || counts < -2.0f || counts > 4097.0f) {
      ++badFrames_;
      badPeriod_ = period; badHigh_ = high;
      return;
    }
    periodTicks_ = period; highTicks_ = high; counts_ = counts;
    frameUs_ = micros();
    ++frames_;
  }
};
#if !defined(ARDUINO_ARCH_STM32)
CheckedPwmEncoder* CheckedPwmEncoder::slots_[AXES] = {};
#endif

CheckedPwmEncoder pwmSensor1(ENCODER_PWM_PINS[0], 0);
CheckedPwmEncoder pwmSensor2(ENCODER_PWM_PINS[1], 1);
CheckedPwmEncoder pwmSensor3(ENCODER_PWM_PINS[2], 2);
CheckedEncoder* const PWM_SENSORS[AXES] = {&pwmSensor1, &pwmSensor2, &pwmSensor3};

CheckedAS5600 i2cSensor1(encoderBus1, ENCODER_SDA_PINS[0], ENCODER_SCL_PINS[0]);
CheckedAS5600 i2cSensor2(encoderBus2, ENCODER_SDA_PINS[1], ENCODER_SCL_PINS[1]);
CheckedAS5600 i2cSensor3(encoderBus3, ENCODER_SDA_PINS[2], ENCODER_SCL_PINS[2]);
CheckedEncoder* encoderFor(int i, CheckedAS5600& i2c) {
  return ENCODER_KINDS[i] == EncoderKind::AS5048_PWM && PWM_SENSORS[i] ? PWM_SENSORS[i] : &i2c;
}
BLDCDriver3PWM driver1(PWM_PINS[0][0], PWM_PINS[0][1], PWM_PINS[0][2], ENABLE_PINS[0]);
BLDCDriver3PWM driver2(PWM_PINS[1][0], PWM_PINS[1][1], PWM_PINS[1][2], ENABLE_PINS[1]);
BLDCDriver3PWM driver3(PWM_PINS[2][0], PWM_PINS[2][1], PWM_PINS[2][2], ENABLE_PINS[2]);

// PWM mode an initialized driver ended up in. On Teensy 4 SimpleFOC sets up
// center-aligned FlexPWM (full resolution, phases synchronized) only when built
// with SIMPLEFOC_TEENSY4_FORCE_CENTER_ALIGNED_3PWM; otherwise it silently falls
// back to 8-bit analogWrite, whose coarse duty steps make the motors whine.
const char* pwmMode(BLDCDriver3PWM& d) {
#if defined(__IMXRT1062__)
  if (!d.initialized || !d.params) return "none";
  return static_cast<TeensyDriverParams*>(d.params)->additional_params ? "center" : "fast8bit";
#else
  return d.initialized ? "timer" : "none";
#endif
}
// 11 is the seller's pole-pair count; CONFIG must explicitly confirm it.
BLDCMotor motor1(11), motor2(11), motor3(11);

enum class Fault : uint8_t { NONE, SENSOR, DRIVER, TIMEOUT, CALIBRATION, ESTOP, TRIAL_LIMIT };
struct Axis {
  BLDCMotor* motor;
  BLDCDriver3PWM* driver;
  CheckedEncoder* sensor;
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
  float velocityI = 0.0f; // configured velocity I; the loop zeroes it while saturated
  float brakeAccel = 0.0f; // rad/s^2 braking curve for position moves; 0 = off
  float targetBase = 0, targetRate = 0;
  uint32_t targetStampUs = 0;
  bool fullBus = false;
  float testTravel = 100.0f;
  float testSpeed = 30.0f;
  uint32_t highStoppedAt = 0;
  bool cooling = false;
};
Axis axes[AXES] = {
    {&motor1, &driver1, encoderFor(0, i2cSensor1)},
    {&motor2, &driver2, encoderFor(1, i2cSensor2)},
    {&motor3, &driver3, encoderFor(2, i2cSensor3)}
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
// Audible tone per axis (TONE command, firmware 17); duration 0 = silent.
struct Tone { uint32_t started = 0, duration = 0; float hz = 0, volts = 0; bool dAxis = false; };
Tone tones[AXES];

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
  tones[i] = Tone{};
  a.motor->voltage.d = 0;
  clearTargetRate(a);
  if (a.hardwareReady) a.motor->disable();
  digitalWrite(ENABLE_PINS[i], LOW);
  if (stress.axis == i) {
    if (a.voltageLimit > AXIS_CONTINUOUS_V[i]) { a.highStoppedAt = millis(); a.cooling = true; }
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
    if (a.voltageLimit > AXIS_CONTINUOUS_V[i]) { a.highStoppedAt = now; a.cooling = true; }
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
        "ff_gain=%.3f i2c_hz=%lu encoder=%s brake=%.3f enc_misses=%lu enc_rejects=%lu enc_gap_max_us=%lu bus_resets=%lu",
        i + 1, a.configured, a.calibrated, a.active, pwmTest.axis == i,
        a.positionMode ? "POS" : "VEL", faultName(a.fault), position(a),
        // Cached: calling getVelocity() here would shift the estimator window.
        a.sensor->cachedVelocity() * (a.calibrated ? float(a.motor->sensor_direction) : 1.0f),
        a.userTarget, a.supply, a.motor->pole_pairs,
        a.voltageLimit, a.velocityLimit, a.alignmentVoltage,
        !a.sensor->failed, !!(a.sensor->magneticStatus & 0x10), a.sensor->allowWeak,
        a.sensor->magneticStatus, (unsigned long)a.sensor->errors,
        a.motor->PID_velocity.P, a.velocityI, a.motor->PID_velocity.D,
        a.motor->PID_velocity.output_ramp,
        a.motor->P_angle.P, a.motor->P_angle.I, a.motor->P_angle.D,
        a.motor->P_angle.output_ramp, a.motor->LPF_velocity.Tf,
        (unsigned long)loopLastUs, (unsigned long)loopWorstUs, (unsigned long)txDropped,
        a.fullBus ? "FULL" : "HALF", a.testTravel, a.testSpeed,
        a.ffGain, (unsigned long)a.sensor->busHz(), a.sensor->kind(), a.brakeAccel,
        (unsigned long)a.sensor->misses, (unsigned long)a.sensor->rejects,
        (unsigned long)a.sensor->gapMaxUs, (unsigned long)a.sensor->busResets);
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

// DIAG: read-only encoder diagnostics with all motors disabled.
void CheckedAS5600::reportDiagnostics(int i) {
  restartBus();
  reply("DIAG %d encoder=AS5600_I2C bus_hz=%lu internal_pullups=%d sda_idle=%d scl_idle=%d ack_0x36=%d cross_check=%d",
        i + 1, (unsigned long)clockHz, USE_INTERNAL_I2C_PULLUPS, sdaLevel(), sclLevel(), respondsAt(0x36),
        crossCheck);
  for (int sample = 0; sample < 3; ++sample) {
    uint8_t angle[5] = {}, field[3] = {}, conf[2] = {};
    bool angleOk = diagnosticRead(0x0B, angle, 5);
    bool fieldOk = diagnosticRead(0x1A, field, 3);
    bool confOk = diagnosticRead(0x07, conf, 2);
    if (!angleOk || !fieldOk || !confOk) {
      reply("DIAG %d sample=%d READ_ERROR angle_ok=%d field_ok=%d conf_ok=%d",
            i + 1, sample + 1, angleOk, fieldOk, confOk);
    } else {
      magneticStatus = angle[0];
      if (!encoderStatusUsable(angle[0], allowWeak)) failed = true;
      reply("DIAG %d sample=%d status=0x%02X detected=%d weak=%d strong=%d "
            "other_bits=0x%02X raw=%u raw_msb=0x%02X agc=%u magnitude=%u conf=0x%02X%02X angle=%u angle_msb=0x%02X",
            i + 1, sample + 1, angle[0], !!(angle[0] & 0x20), !!(angle[0] & 0x10),
            !!(angle[0] & 0x08), angle[0] & 0xC7,
            ((unsigned(angle[1]) << 8) | angle[2]) & 0x0FFF, angle[1], field[0],
            ((unsigned(field[1]) << 8) | field[2]) & 0x0FFF, conf[0], conf[1],
            ((unsigned(angle[3]) << 8) | angle[4]) & 0x0FFF, angle[3]);
    }
  }
}

void CheckedPwmEncoder::reportDiagnostics(int i) {
  reply("DIAG %d encoder=AS5048_PWM pin=%d pin_level=%d capture=%d clock_hz=%lu",
        i + 1, pin_, digitalRead(pin_), ready_, (unsigned long)clockHz_);
  for (int sample = 0; sample < 3; ++sample) {
    delay(3);
    noInterrupts();
    const uint32_t frames = frames_, bad = badFrames_, at = frameUs_, period = periodTicks_, high = highTicks_;
    const uint32_t badPeriod = badPeriod_, badHigh = badHigh_;
    const float counts = counts_;
    interrupts();
    const float tick = clockHz_ ? 1e6f / float(clockHz_) : 0.0f;
    reply("DIAG %d sample=%d frames=%lu bad_frames=%lu period_us=%.2f high_us=%.2f "
          "duty=%.5f counts=%.1f angle_deg=%.2f age_us=%lu last_bad_period_us=%.2f last_bad_high_us=%.2f",
          i + 1, sample + 1, (unsigned long)frames, (unsigned long)bad, period * tick, high * tick,
          period ? float(high) / float(period) : 0.0f, counts,
          constrain(counts, 0.0f, 4095.0f) * (360.0f / 4096.0f), (unsigned long)(micros() - at),
          badPeriod * tick, badHigh * tick);
  }
  if (!frames_ || micros() - frameUs_ > STALE_US) markLost();
}

void diagnoseEncoder(int i) {
  Axis& a = axes[i];
  a.sensor->reportDiagnostics(i);
  if (a.sensor->failed) { a.fault = Fault::SENSOR; a.calibrated = false; }
  reply("OK DIAG %d", i + 1);
}

void scanEncoderBus(int i) {
  CheckedAS5600* bus = axes[i].sensor->i2c();
  if (!bus) { reply("ERR SCAN_NEEDS_I2C_ENCODER encoder=%s", axes[i].sensor->kind()); return; }
  bus->restartBus();
  int found = 0;
  // Include 0x06 because some alternative motor-encoder ICs use that address.
  for (uint8_t address = 0x06; address <= 0x77; ++address) {
    watchdogFeed();
    if (bus->respondsAt(address)) {
      ++found;
      reply("SCAN %d address=0x%02X", i + 1, address);
    }
  }
  reply("OK SCAN %d found=%d sda_idle=%d scl_idle=%d", i + 1, found,
        bus->sdaLevel(), bus->sclLevel());
}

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

bool calibrationValid(const SavedCalibration& record, int axis) {
  return record.magic == CAL_MAGIC && record.axis == uint32_t(axis) &&
      record.checksum == calibrationChecksum(record);
}

#if defined(ARDUINO_ARCH_STM32)
// H753ZI bank 2, sector 7. Append one H7 flashword per explicit save.
constexpr uintptr_t CAL_FLASH_START = 0x081E0000;
constexpr uintptr_t CAL_FLASH_END = 0x08200000;

uintptr_t findCalibration(int axis, SavedCalibration& latest) {
  latest = {};
  for (uintptr_t addr = CAL_FLASH_START; addr < CAL_FLASH_END; addr += sizeof(latest)) {
    SavedCalibration record;
    memcpy(&record, reinterpret_cast<const void*>(addr), sizeof(record));
    const auto* bytes = reinterpret_cast<const uint8_t*>(&record);
    bool blank = true;
    for (size_t i = 0; i < sizeof(record); ++i) blank &= bytes[i] == 0xff;
    if (blank) return addr;
    if (calibrationValid(record, axis)) latest = record;
  }
  return CAL_FLASH_END;
}

void loadCalibration(int axis, SavedCalibration& latest) { findCalibration(axis, latest); }

// Returns nullptr on success, otherwise the ERR token.
const char* storeCalibration(const SavedCalibration& record) {
  SavedCalibration latest;
  const uintptr_t next = findCalibration(int(record.axis), latest);
  if (next == CAL_FLASH_END) return "CAL_STORAGE_FULL";
  if (HAL_FLASH_Unlock() != HAL_OK) return "CAL_FLASH_WRITE";
  const auto result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD, next,
                                         reinterpret_cast<uintptr_t>(&record));
  HAL_FLASH_Lock();
  SCB_InvalidateDCache_by_Addr(reinterpret_cast<uint32_t*>(next), sizeof(record));
  if (result != HAL_OK || memcmp(&record, reinterpret_cast<const void*>(next), sizeof(record))) {
    return "CAL_FLASH_WRITE";
  }
  return nullptr;
}
#else
// Teensy 4.1: one record per axis in the core's wear-levelled flash EEPROM.
// Survives reset and ordinary uploads.
int calibrationAddress(int axis) { return (axis - 1) * int(sizeof(SavedCalibration)); }

void loadCalibration(int axis, SavedCalibration& latest) {
  EEPROM.get(calibrationAddress(axis), latest);
  if (!calibrationValid(latest, axis)) latest = {};
}

const char* storeCalibration(const SavedCalibration& record) {
  EEPROM.put(calibrationAddress(int(record.axis)), record);
  SavedCalibration readBack;
  EEPROM.get(calibrationAddress(int(record.axis)), readBack);
  return memcmp(&record, &readBack, sizeof(record)) ? "CAL_FLASH_WRITE" : nullptr;
}
#endif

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
    reply("INFO THREE_AXIS_FOC version=18 zero_value=1 tone=1 tone_hz=50..2000 tone_max_ms=3000 board=%s encoders=%s,%s,%s continuous_voltage=%g,%g,%g burst_voltage=%g,%g,%g align_voltage=%g,%g,%g anti_windup=1 brake_cmd=1 feed_forward=1 target_extrapolate_ms=%lu targets_skip=1 pos_query=1 i2c_hz_cmd=1 max_trial_ms=5000 hold_max_ms=30000 hold_travel_deg=30 hold_speed_abort=5 trial_voltage_cap=%.2f telemetry_max_hz=50 modulation=SVPWM default_driver_fraction=0.5 open_max_V=1.5 open_default_ms=10000 open_speed_max=2.0 stress=1 max_reference_speed=%.2f high_max_ms=%lu cooldown_ms=%lu hold_motion_guard_optout=1 saved_calibration=1 i2c_bridge_us=%lu pwm=%s,%s,%s pwm_hz=%lu,%lu,%lu i2c_filter=%lu",
          FIRMWARE_BOARD, axes[0].sensor->kind(), axes[1].sensor->kind(), axes[2].sensor->kind(),
          AXIS_CONTINUOUS_V[0], AXIS_CONTINUOUS_V[1], AXIS_CONTINUOUS_V[2],
          AXIS_BURST_V[0], AXIS_BURST_V[1], AXIS_BURST_V[2],
          AXIS_ALIGN_V[0], AXIS_ALIGN_V[1], AXIS_ALIGN_V[2],
          (unsigned long)TARGET_EXTRAPOLATE_MS, TRIAL_MAX_VOLTAGE, HARD_VELOCITY_LIMIT,
          (unsigned long)STRESS_HIGH_MAX_MS, (unsigned long)STRESS_COOLDOWN_MS,
          (unsigned long)AS5600_MAX_GAP_US,
          pwmMode(driver1), pwmMode(driver2), pwmMode(driver3),
          (unsigned long)driver1.pwm_frequency, (unsigned long)driver2.pwm_frequency,
          (unsigned long)driver3.pwm_frequency,
#if defined(__IMXRT1062__)
          (unsigned long)i2cGlitchFilterCycles(I2C_CLOCK_HZ)); return;
#else
          0ul); return;
#endif
  }
  if (!strcmp(cmd, "HELP") && count == 1) {
    reply("HELP PING | STATUS [axis] | CONFIG axis supply_V pole_pairs | "
          "LIMIT axis phase_V velocity_rad_s align_V | PID axis POS|VEL P I D ramp | "
          "FILTER axis seconds | MODE axis POS|VEL | CAL axis | ENABLE axis | "
          "DISABLE axis | ZERO axis [position] | TARGET axis value | TARGETS value1 value2 value3 | "
          "CLEAR axis | DIAG axis | SCAN axis | PWMTEST axis | "
          "ALLOWWEAK axis ON|OFF | STREAM axis hz duration_ms | STREAM OFF | "
          "TRIAL axis POS|VEL amplitude duration_ms | SENSOR_DT axis seconds | INFO | ESTOP | CLEARSTOP");
    reply("HELP OPEN axis [volts [rad_s]]: 0.3..1.5 V, speed 0.5..2 rad/s, no encoder/PID | HOLD axis duration_ms: fixed position 500..30000 ms");
    reply("HELP POWER axis HALF|FULL | GUARD axis travel_rad measured_speed_rad_s | TEST axis SPEED|REV|STEP|SNAP|SINE|HOLD amplitude duration_ms [frequency_hz]");
    reply("HELP TEST axis HOLD 0 duration_ms NO_MOTION_GUARD : timed hold without travel or speed trip at or below the axis's continuous voltage (INFO continuous_voltage)");
    reply("HELP TONE axis hz volts duration_ms [Q|D] | TONE axis OFF : audible tone on an enabled axis, 50..2000 Hz, volts up to the continuous cap, at most 3000 ms per note");
    reply("HELP PWMHZ 1 [24000|25000|32000] : read or change axis 1 PWM carrier while all axes are disabled");
    reply("HELP TARGET axis pos [rate_rad_s] | TARGETS p1 p2 p3 [r1 r2 r3] ('-' skips an axis) | POS | "
          "FFGAIN axis 0..1.5 | BRAKE axis rad_s2 (0=off) | I2CHZ axis [100000|400000|1000000]"); return;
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
#if !defined(ARDUINO_ARCH_STM32)
    // The Teensy center-aligned FlexPWM setup is fixed at boot; edit
    // PWM_FREQUENCY_HZ in board_config.h to change it.
    if (count == 3) { reply("ERR PWMHZ_FIXED_SET_PWM_FREQUENCY_HZ_IN_BOARD_CONFIG"); return; }
    reply("OK PWMHZ %d requested_hz=%ld fixed=1", id, long(a.driver->pwm_frequency)); return;
#else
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
#endif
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
    if (noMotionGuard && (profile != StressProfile::HOLD || !found || a.voltageLimit > AXIS_CONTINUOUS_V[i])) {
      reply("ERR NO_MOTION_GUARD_REQUIRES_HOLD_AT_MOST_%.0fV", AXIS_CONTINUOUS_V[i]); return;
    }
    if (!found || !number(tokens[3], amplitude) || !integer(tokens[4], 500, 30000, duration) ||
        (count == 6 && !noMotionGuard && !number(tokens[5], frequency)) ||
        !stressValid(profile, amplitude, duration, frequency, a.voltageLimit, a.velocityLimit, AXIS_CONTINUOUS_V[i]) ||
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
    CheckedAS5600* bus = a.sensor->i2c();
    if (!bus) {
      // Accept and ignore, so one setup sequence works for every axis.
      reply("OK I2CHZ %d hz=0 encoder=%s not_applicable=1", id, a.sensor->kind()); return;
    }
    if (count == 3) {
      int hz = 0;
      if (!allDisabled()) { reply("ERR DISABLE_ALL_FIRST"); return; }
      if (!integer(tokens[2], 100000, 1000000, hz) || (hz != 100000 && hz != 400000 && hz != 1000000)) {
        reply("ERR I2CHZ_100000_400000_OR_1000000"); return;
      }
      bus->clockHz = uint32_t(hz);
      // Restart at the new clock and require a clean probe; calibration is
      // unaffected because the encoder reading itself does not change.
      if (!a.sensor->recover()) { a.fault = Fault::SENSOR; a.calibrated = false; }
    }
    reply("OK I2CHZ %d hz=%lu sensor_ok=%d i2c_errors=%lu", id, (unsigned long)bus->clockHz,
          !a.sensor->failed, (unsigned long)a.sensor->errors); return;
  }
  if (!strcmp(cmd, "FFGAIN") && count == 3) {
    float gain = 0;
    if (!number(tokens[2], gain) || gain < 0 || gain > 1.5f) { reply("ERR FFGAIN_RANGE_0_TO_1.5"); return; }
    a.ffGain = gain;
    a.motor->feed_forward_velocity = gain * a.targetRate;
    reply("OK FFGAIN %d %.3f", id, gain); return;
  }
  if (!strcmp(cmd, "BRAKE") && count == 3) {
    float accel = 0;
    if (!number(tokens[2], accel) || accel < 0 || accel > 1000.0f) { reply("ERR BRAKE_RANGE_0_TO_1000"); return; }
    a.brakeAccel = accel;
    if (accel == 0) a.motor->velocity_limit = a.velocityLimit;
    reply("OK BRAKE %d %.3f", id, accel); return;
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
    loopWorstUs = 0; // so STATUS worst_us covers the run that follows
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
        voltage <= 0 || voltage > AXIS_BURST_V[i] || velocity <= 0 || velocity > HARD_VELOCITY_LIMIT ||
        align <= 0 || align > voltage || align > AXIS_ALIGN_V[i] ||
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
    if (vel) a.velocityI = integral;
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
    loadCalibration(id, saved);
    if (!strcmp(cmd, "SAVE_CAL")) {
      if (!a.calibrated) { reply("ERR CALIBRATE_FIRST"); return; }
      SavedCalibration record = {CAL_MAGIC, uint32_t(id), uint32_t(a.motor->pole_pairs),
                                 int32_t(a.motor->sensor_direction), a.motor->zero_electric_angle, {}, 0};
      record.checksum = calibrationChecksum(record);
      // Re-saving the current record writes nothing.
      const char* error = memcmp(&record, &saved, sizeof(record)) ? storeCalibration(record) : nullptr;
      if (error) { reply("ERR %s", error); return; }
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
    if (a.voltageLimit > AXIS_CONTINUOUS_V[i]) { reply("ERR HIGH_VOLTAGE_REQUIRES_TIMED_TEST"); return; }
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
  if (!strcmp(cmd, "ZERO") && (count == 2 || count == 3)) {
    // ZERO axis [position]: the current pose reads as position (rad, default 0),
    // e.g. a counterweighted joint that rests at 90 deg (2026-12-04).
    float here = 0;
    if (count == 3 && (!number(tokens[2], here) || fabsf(here) > 2 * PI)) { reply("ERR ZERO_VALUE"); return; }
    if (a.active || cal.axis >= 0 || pwmTest.axis >= 0 || a.sensor->failed) { reply("ERR DISABLE_AND_CHECK_SENSOR_FIRST"); return; }
    a.sensor->update();
    if (a.sensor->failed) { reply("ERR SENSOR_OR_MAGNET"); return; }
    a.origin = mechanicalAngle(a) - here;
    setTarget(a, here, 0);
    resetControllers(a); reply("OK ZERO %d", id); return;
  }
  if (!strcmp(cmd, "TONE") && count == 3 && !strcmp(tokens[2], "OFF")) {
    tones[i] = Tone{}; reply("OK TONE %d OFF", id); return;
  }
  if (!strcmp(cmd, "TONE") && (count == 5 || count == 6)) {
    // Plays only on top of continuous control: ENABLE the axis first.
    float hz = 0, volts = 0; int ms = 0;
    if (!a.active || trial.axis == i || stress.axis == i) { reply("ERR ENABLE_FIRST"); return; }
    const float cap = fminf(AXIS_CONTINUOUS_V[i], a.voltageLimit);
    const bool dAxis = count == 6 && !strcmp(tokens[5], "D");
    if (!number(tokens[2], hz) || !number(tokens[3], volts) ||
        !integer(tokens[4], int(TONE_MIN_MS), int(TONE_MAX_MS), ms) ||
        (count == 6 && !dAxis && strcmp(tokens[5], "Q")) || !toneValid(hz, volts, uint32_t(ms), cap)) {
      reply("ERR TONE_RANGE max_volts=%.3f", cap); return;
    }
    tones[i] = Tone{micros(), uint32_t(ms) * 1000u, hz, volts, dAxis};
    reply("OK TONE %d hz=%.2f volts=%.3f duration_ms=%d axis=%s", id, hz, volts, ms, dAxis ? "D" : "Q"); return;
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
  watchdogBegin(); // enabled after blocking boot setup
  reply("READY THREE_AXIS_FOC 13 baud=115200 units=rad,rad/s timeout_ms=1000 "
        "volatile_settings=1 i2c_hz=%lu internal_pullups=%d",
        (unsigned long)I2C_CLOCK_HZ, USE_INTERNAL_I2C_PULLUPS);
}

void loop() {
  watchdogFeed();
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
      // Clamping anti-windup: while the drive sits at its voltage cap, hold the
      // velocity integral instead of growing it. Integral built up during a
      // saturated push or a big step otherwise unwinds as a large rebound
      // (90 deg step on the loaded base: 38 deg overshoot before this).
      a.motor->PID_velocity.I =
          fabsf(a.motor->voltage.q) >= 0.98f * a.motor->voltage_limit ? 0.0f : a.velocityI;
      // Braking curve: cap the speed setpoint at the speed from which the axis
      // can still stop at the target with BRAKE deceleration, sqrt(2*a*|err|).
      // A plain P loop holds full speed until P*err falls below the cap, too
      // late for a loaded axis to stop, so large steps overshoot.
      if (a.positionMode && a.brakeAccel > 0) {
        const float err = fabsf(a.motor->target - a.motor->shaft_angle);
        a.motor->velocity_limit = fminf(a.velocityLimit,
            sqrtf(2.0f * a.brakeAccel * err) + fabsf(a.motor->feed_forward_velocity));
      } else {
        a.motor->velocity_limit = a.velocityLimit;
      }
      a.motor->move();
      Tone& t = tones[i];
      if (t.duration) {
        const uint32_t elapsed = micros() - t.started;
        if (elapsed >= t.duration) t = Tone{}; // move() already reset voltage.d
        else {
          const float s = toneSample(t.hz, t.volts, elapsed, t.duration);
          const float limit = a.motor->voltage_limit;
          if (t.dAxis) a.motor->voltage.d = toneClampD(a.motor->voltage.q, s, limit);
          else a.motor->voltage.q = toneClampQ(a.motor->voltage.q, s, limit);
        }
      }
    }
  }
  runCalibration();
  finishPwmTestIfExpired();
  emitTelemetry();
  flushReplies();
  loopLastUs = micros() - started;
  if (loopLastUs > loopWorstUs) loopWorstUs = loopLastUs;
}
