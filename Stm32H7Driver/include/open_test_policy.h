#pragma once
#include <stdint.h>

constexpr uint32_t OPEN_DURATION_MS = 10000;
constexpr float OPEN_TURN_RAD = 6.28318530718f;
constexpr bool openVoltageValid(float volts, float limit) {
  return volts >= 0.3f && volts <= 1.5f && volts <= limit;
}
// Half-second alignment, one commanded turn over nine seconds, half-second hold.
constexpr float openDisplacement(uint32_t elapsed, uint32_t movingMs = 9000) {
  return elapsed < 500 ? 0.0f : elapsed >= 500 + movingMs ? OPEN_TURN_RAD :
      OPEN_TURN_RAD * float(elapsed - 500) / float(movingMs);
}
constexpr bool openSpeedValid(float speed) { return speed >= 0.5f && speed <= 2.0f; }
static_assert(openVoltageValid(0.7f, 1.0f), "default excitation");
static_assert(openVoltageValid(1.5f, 1.5f), "upper excitation");
static_assert(!openVoltageValid(1.51f, 3.0f), "hard excitation cap");
static_assert(!openVoltageValid(1.5f, 1.0f), "configured limit");
static_assert(!openVoltageValid(-1.0f, 1.0f), "positive excitation");
static_assert(openDisplacement(0) == 0, "start aligned");
static_assert(openDisplacement(500) == 0, "alignment hold");
static_assert(openDisplacement(9500) == OPEN_TURN_RAD, "one turn only");
static_assert(openDisplacement(10000) == OPEN_TURN_RAD, "end hold");
static_assert(openDisplacement(4500, 4000) == OPEN_TURN_RAD, "faster turn endpoint");
static_assert(openSpeedValid(2.0f) && !openSpeedValid(2.01f), "open speed cap");
