#pragma once
#include <stdint.h>

// AS5600 STATUS: MD bit 5, ML bit 4, MH bit 3. Other bits are not used.
// Weak-field acceptance is opt-in; missing/strong magnet remains a fault.
constexpr bool encoderStatusUsable(uint8_t status, bool allowWeak) {
  return (status & 0x20) != 0 && (status & 0x08) == 0 &&
         (allowWeak || (status & 0x10) == 0);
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
