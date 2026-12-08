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
constexpr float AS5600_JUMP_PER_S = 10.0f; // rad/s of prediction uncertainty
constexpr float as5600JumpLimit(float dtSeconds) { return AS5600_MAX_JUMP_RAD + AS5600_JUMP_PER_S * dtSeconds; }
constexpr float AS5600_MAX_SPEED = 100.0f; // clamp on the extrapolation velocity, rad/s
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
