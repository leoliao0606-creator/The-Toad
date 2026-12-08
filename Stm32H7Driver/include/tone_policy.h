#pragma once
#include <stdint.h>
#include <math.h>

// TONE (firmware 17): an audible AC voltage added on top of an enabled axis's
// own position/velocity control, so the windings work as a speaker. The axis
// keeps holding its target; the control loop runs at about 6 kHz, so the
// pitch is clean up to roughly 2 kHz.
//
// Safety: the tone only plays on an axis already ENABLEd (continuous mode,
// never during TEST/TRIAL/CAL/OPEN/PWMTEST), its amplitude is at most the
// axis's continuous voltage cap (AXIS_CONTINUOUS_V) and its configured LIMIT,
// and the tone plus the control voltage is clamped to that same LIMIT, so the
// winding never sees more than ENABLE already allows. A sine at that peak
// heats the motor less than a stall at the same cap. Each TONE ends by itself
// after at most TONE_MAX_MS; DISABLE, ESTOP, a fault or the 1 s heartbeat
// timeout silence it at once.
constexpr float TONE_MIN_HZ = 50.0f;
constexpr float TONE_MAX_HZ = 2000.0f;
constexpr uint32_t TONE_MIN_MS = 10;
constexpr uint32_t TONE_MAX_MS = 3000;
// Linear fade in and out, so notes start and stop without a click.
constexpr uint32_t TONE_RAMP_US = 3000;

constexpr bool toneValid(float hz, float volts, uint32_t ms, float cap) {
  return hz >= TONE_MIN_HZ && hz <= TONE_MAX_HZ && volts > 0.0f && volts <= cap &&
      ms >= TONE_MIN_MS && ms <= TONE_MAX_MS;
}

// Tone voltage elapsedUs into a note durationUs long (0 once it has ended).
inline float toneSample(float hz, float volts, uint32_t elapsedUs, uint32_t durationUs) {
  if (elapsedUs >= durationUs) return 0.0f;
  const uint32_t ramp = durationUs / 2 < TONE_RAMP_US ? durationUs / 2 : TONE_RAMP_US;
  float envelope = 1.0f;
  if (ramp) {
    const uint32_t edge = elapsedUs < durationUs - elapsedUs ? elapsedUs : durationUs - elapsedUs;
    if (edge < ramp) envelope = float(edge) / float(ramp);
  }
  // Phase in cycles, wrapped: 2 kHz x 3 s keeps the float error under 1e-3 cycle.
  const float cycles = hz * (float(elapsedUs) * 1e-6f);
  return volts * envelope * sinf(6.2831853072f * (cycles - floorf(cycles)));
}

// Clamp the tone so the total stays within the axis's voltage limit. On the
// q axis it adds to the control voltage; on the d axis it is orthogonal to it.
inline float toneClampQ(float controlQ, float tone, float limit) {
  const float total = controlQ + tone;
  return total > limit ? limit : (total < -limit ? -limit : total);
}
inline float toneClampD(float controlQ, float tone, float limit) {
  const float room2 = limit * limit - controlQ * controlQ;
  const float room = room2 > 0.0f ? sqrtf(room2) : 0.0f;
  return tone > room ? room : (tone < -room ? -room : tone);
}

static_assert(toneValid(440, 3, 500, 6), "a normal note");
static_assert(!toneValid(440, 6.5f, 500, 6), "amplitude above the continuous cap");
static_assert(!toneValid(4000, 3, 500, 6), "above the clean-pitch range");
static_assert(!toneValid(440, 3, 5000, 6), "each note ends by itself");
static_assert(!toneValid(440, 0, 500, 6), "zero amplitude is TONE OFF");
