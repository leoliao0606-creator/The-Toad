#pragma once
#include <stdint.h>

// AS5600 STATUS: MD bit 5, ML bit 4, MH bit 3. Other bits are not used.
// Weak-field acceptance is opt-in; missing/strong magnet remains a fault.
constexpr bool encoderStatusUsable(uint8_t status, bool allowWeak) {
  return (status & 0x20) != 0 && (status & 0x08) == 0 &&
         (allowWeak || (status & 0x10) == 0);
}

// Missed-sample tolerance for the AS5600 (firmware 16). On the Teensy rig its
// I2C bus runs ~1.5 m past the motors, and PWM noise corrupts or stalls the
// odd transaction. A failed, implausible or bad-status read is skipped: the
// angle is extrapolated from the last good angle and velocity until the next
// good sample, and the sensor fails only after AS5600_MAX_GAP_US without one.
constexpr uint32_t AS5600_MAX_GAP_US = 10000;
// A good read further than as5600JumpLimit(dt) from the prediction is
// treated as corrupt unless the next read agrees with it. A flipped bit 6 or
// higher moves the angle >= 0.098 rad; the dt term covers velocity error.
constexpr float AS5600_MAX_JUMP_RAD = 0.05f;
// Reads in a row that must agree before a jump is believed (was 2: one
// repeat). With the 25 kHz PWM, 50-56 deg one-sample spikes still got
// through with 2 (2026-12-07). The joint can't jump; this only delays
// accepting a real angle after a long bridged gap by one read.
constexpr uint8_t AS5600_CONFIRM_READS = 3;
constexpr float AS5600_JUMP_PER_S = 10.0f; // rad/s of prediction uncertainty
constexpr float as5600JumpLimit(float dtSeconds) { return AS5600_MAX_JUMP_RAD + AS5600_JUMP_PER_S * dtSeconds; }
// Clamp on the extrapolation velocity, rad/s. The joint never moves faster
// than ~6 rad/s; at 100 a bad velocity estimate bridged a 10 ms gap into a
// 56 deg one-sample spike (2026-12-07). At 12 a bridge errs at most ~7 deg.
constexpr float AS5600_MAX_SPEED = 12.0f;
// Each sample reads STATUS..ANGLE (0x0B-0x0F) in one transaction: RAW ANGLE
// and ANGLE are two copies of the same 12-bit sample unless ZPOS/MPOS/MANG
// scale ANGLE (then probe() turns the comparison off). PWM noise on the long
// bus corrupts bytes; a sample whose copies disagree is skipped like a
// failed read. Since the 25 kHz PWM (2026-12-07) single corrupt reads got
// past the jump check: -40 and -58 deg steps in one 10 ms sample. The top
// nibble of each high byte is not zero on the rig's AS5600 (raw_msb=0x8D),
// so only the 12-bit values are compared.
constexpr uint16_t AS5600_COPY_TOLERANCE = 8; // counts (0.7 deg); HYST adds at most 3
// Counts between the 12-bit RAW ANGLE and ANGLE, the short way round.
constexpr uint16_t as5600CopyGap(uint8_t rawHi, uint8_t rawLo, uint8_t angHi, uint8_t angLo) {
  return [](int d) { d = d < 0 ? -d : d; return uint16_t(d > 2048 ? 4096 - d : d); }(
      (((rawHi & 0x0F) << 8) | rawLo) - (((angHi & 0x0F) << 8) | angLo));
}
static_assert(as5600CopyGap(0x0A, 0xBC, 0x0A, 0xBC) == 0, "equal copies");
static_assert(as5600CopyGap(0x0F, 0xFE, 0x00, 0x01) == 3, "copies straddling the wrap");
static_assert(as5600CopyGap(0x02, 0x00, 0x00, 0x00) == 512, "a flipped bit 9 shows");
static_assert(as5600CopyGap(0x8D, 0xBA, 0x0D, 0xBA) == 0, "unused top bits are ignored");
// All-ones angle bytes: the sensor didn't drive SDA and the line floated high
// (both copies read 0xFFF, so they agree). On the rig this showed as the same
// -51 deg position spike every time (2026-12-07), past the 3-read check. A
// genuine 4095 is 1 of 4096 positions; skipping it only bridges one sample.
constexpr bool as5600FloatingHigh(uint8_t rawHi, uint8_t rawLo, uint8_t angHi, uint8_t angLo) {
  return (rawHi & 0x0F) == 0x0F && rawLo == 0xFF && (angHi & 0x0F) == 0x0F && angLo == 0xFF;
}
static_assert(as5600FloatingHigh(0xFF, 0xFF, 0xFF, 0xFF), "all ones");
static_assert(!as5600FloatingHigh(0x0F, 0xFE, 0x0F, 0xFE), "4094 is a real angle");

// The Teensy Wire library waits up to 15 ms on a pin held low; flag it sooner.
constexpr uint32_t AS5600_PIN_LOW_TIMEOUT_US = 1000;

// Clear the bus only if it stays busy this long (idle detection needs ~250 us).
constexpr uint32_t AS5600_BUSY_CLEAR_US = 600;

// Wrap an angle difference into [-pi, pi).
inline float wrapPi(float x) {
  const float twoPi = 6.2831853072f;
  x = x - twoPi * float(int(x / twoPi));
  if (x >= 3.1415926536f) x -= twoPi;
  if (x < -3.1415926536f) x += twoPi;
  return x;
}

// Compile-time regression cases for the critical acceptance boundaries.
static_assert(encoderStatusUsable(0x20, false), "Healthy magnet must pass");
static_assert(encoderStatusUsable(0x63, false), "Unspecified bits must not change policy");
static_assert(!encoderStatusUsable(0x73, false), "User's weak reading is strict by default");
static_assert(encoderStatusUsable(0x73, true), "Explicit override accepts user's weak reading");
static_assert(!encoderStatusUsable(0x00, true), "Override must not accept absent magnet");
static_assert(!encoderStatusUsable(0x10, true), "Weak bit alone is not magnet detection");
static_assert(!encoderStatusUsable(0x28, true), "Strong field remains a fault");
static_assert(!encoderStatusUsable(0x38, true), "Strong field wins over weak override");
