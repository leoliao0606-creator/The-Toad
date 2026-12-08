#pragma once
#include <stdint.h>
#include <math.h>

enum class StressProfile : uint8_t { SPEED, REV, STEP, SNAP, SINE, HOLD };
constexpr float STRESS_MAX_TRAVEL = 500.0f;
constexpr float STRESS_MAX_ABORT_SPEED = 100.0f;
// Above an axis's continuous ceiling (AXIS_CONTINUOUS_V), TEST runs are timed
// bursts. This default only serves the compile-time checks below.
constexpr float STRESS_HIGH_VOLTAGE = 6.0f;
constexpr uint32_t STRESS_HIGH_MAX_MS = 2000;
constexpr uint32_t STRESS_COOLDOWN_MS = 5000;
constexpr float INV_SQRT_3 = 0.5773502692f;
constexpr bool stressPosition(StressProfile p) {
  return p != StressProfile::SPEED && p != StressProfile::REV;
}
constexpr uint32_t stressMaxDuration(StressProfile p, float voltage, float highVoltage = STRESS_HIGH_VOLTAGE) {
  return voltage > highVoltage ? STRESS_HIGH_MAX_MS :
      (p == StressProfile::HOLD ? 30000 : 8000);
}
constexpr bool stressValid(StressProfile p, float amplitude, uint32_t ms,
                           float frequency, float voltage, float velocityLimit,
                           float highVoltage = STRESS_HIGH_VOLTAGE) {
  return amplitude == amplitude && frequency >= 0.1f && frequency <= 5.0f &&
      ms >= 500 && ms <= stressMaxDuration(p, voltage, highVoltage) &&
      (p == StressProfile::HOLD ? amplitude == 0 :
       (amplitude != 0 && fabsf(amplitude) <=
        (stressPosition(p) ? 6.2831853072f : velocityLimit)));
}
inline float stressTarget(StressProfile p, float amplitude, uint32_t elapsed,
                         uint32_t duration, float frequency) {
  const float t = float(elapsed) / duration;
  switch (p) {
    case StressProfile::SPEED: return t < 0.1f || t >= 0.8f ? 0 : amplitude;
    case StressProfile::REV: return t < 0.1f || t >= 0.8f ? 0 : (t < 0.45f ? amplitude : -amplitude);
    case StressProfile::STEP: return t < 0.1f || t >= 0.55f ? 0 : amplitude;
    case StressProfile::SNAP: return t < 0.1f || t >= 0.7f ? 0 : (t < 0.4f ? amplitude : -amplitude);
    case StressProfile::SINE: {
      const float envelope = fminf(1.0f, fminf(t / 0.1f, (1.0f - t) / 0.1f));
      return amplitude * fmaxf(0.0f, envelope) * sinf(6.2831853072f * frequency * elapsed / 1000.0f);
    }
    case StressProfile::HOLD: return 0;
  }
  return 0;
}
// Analytic target rate used as velocity feed-forward. Only SINE is smooth;
// steps have no finite rate, so they rely on feedback alone.
inline float stressRate(StressProfile p, float amplitude, uint32_t elapsed,
                        uint32_t duration, float frequency) {
  if (p != StressProfile::SINE) return 0;
  const float t = float(elapsed) / duration;
  const float envelope = fmaxf(0.0f, fminf(1.0f, fminf(t / 0.1f, (1.0f - t) / 0.1f)));
  const float w = 6.2831853072f * frequency;
  return amplitude * envelope * w * cosf(w * elapsed / 1000.0f);
}
static_assert(stressValid(StressProfile::SPEED, 20, 2000, 1, 7, 30), "bounded extended speed test");
static_assert(!stressValid(StressProfile::SPEED, 20, 2001, 1, 7, 30), "high voltage deadline");
static_assert(!stressValid(StressProfile::SPEED, 31, 2000, 1, 3, 30), "reference speed bound");
static_assert(stressValid(StressProfile::HOLD, 0, 15000, 1, 3, 30), "manual feedback test");
static_assert(stressValid(StressProfile::SINE, 0.2f, 8000, 1, 6, 30), "continuous ceiling is untimed");
static_assert(!stressValid(StressProfile::STEP, 7, 2000, 1, 3, 30), "position amplitude bound");
