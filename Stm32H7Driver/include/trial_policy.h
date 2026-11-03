#pragma once
#include <stdint.h>

// Deliberately conservative commissioning limits, independent of host software.
constexpr float TRIAL_MAX_VOLTAGE = 3.0f;
constexpr float TRIAL_MAX_TRAVEL = 2.0f;
constexpr float TRIAL_MAX_FROM_ZERO = 2.0f;
constexpr float TRIAL_MAX_SPEED = 4.0f;
// Manual perturbations need more room than scripted commissioning moves.
constexpr float HOLD_MAX_TRAVEL = 0.5235987756f; // 30 degrees from hold start
constexpr float HOLD_MAX_SPEED = 5.0f;         // measured rad/s abort threshold
constexpr float guardedTravel(bool hold) { return hold ? HOLD_MAX_TRAVEL : TRIAL_MAX_TRAVEL; }
constexpr float guardedSpeed(bool hold) { return hold ? HOLD_MAX_SPEED : TRIAL_MAX_SPEED; }
constexpr uint32_t TRIAL_SPEED_GRACE_MS = 20;
constexpr uint32_t TRIAL_MAX_DURATION_MS = 5000;
constexpr uint32_t HOLD_MAX_DURATION_MS = 30000;
constexpr bool holdRequestValid(uint32_t duration) {
  return duration >= 500 && duration <= HOLD_MAX_DURATION_MS;
}
constexpr bool trialRequestValid(bool pos, float target, uint32_t duration) {
  return duration >= 500 && duration <= TRIAL_MAX_DURATION_MS &&
      target == target && target != 0 &&
      target >= -(pos ? 0.10f : 0.40f) && target <= (pos ? 0.10f : 0.40f);
}
// Rest, positive step, negative/return step, rest. No host scheduling needed.
constexpr float trialProfile(bool pos, float target, uint32_t elapsed, uint32_t duration) {
  return elapsed < duration / 10 ? 0.0f :
      elapsed < duration / 2 ? target :
      elapsed < duration * 9 / 10 ? (pos ? 0.0f : -target) : 0.0f;
}
static_assert(trialRequestValid(true, 0.1f, 2000), "position boundary");
static_assert(!trialRequestValid(true, 0.101f, 2000), "position bound");
static_assert(trialRequestValid(false, -0.4f, 500), "velocity boundary");
static_assert(!trialRequestValid(false, 0.401f, 1000), "velocity bound");
static_assert(!trialRequestValid(false, 0.2f, 5001), "time bound");
static_assert(trialRequestValid(true, 0.06f, 5000), "long hold boundary");
static_assert(!trialRequestValid(false, 0.0f, 1000), "nonzero step");
static_assert(trialProfile(false, 0.2f, 0, 1000) == 0, "starts stopped");
static_assert(trialProfile(false, 0.2f, 200, 1000) == 0.2f, "positive step");
static_assert(trialProfile(false, 0.2f, 600, 1000) == -0.2f, "reverse step");
static_assert(trialProfile(true, 0.1f, 600, 1000) == 0, "position returns");
static_assert(trialProfile(false, 0.2f, 950, 1000) == 0, "ends stopped");
static_assert(holdRequestValid(15000), "manual holding window");
static_assert(!holdRequestValid(30001), "hold deadline cap");
static_assert(!holdRequestValid(499), "hold minimum");
static_assert(trialProfile(true, 0.0f, 10000, 15000) == 0, "hold target stays fixed");
static_assert(guardedTravel(true) > 0.52f && guardedTravel(true) < 0.525f, "30-degree hold envelope");
static_assert(guardedSpeed(true) == 5.0f, "manual release speed envelope");
