// Probe for the signal on A0: logic-level edge timing and analog statistics.
#include <Arduino.h>

constexpr int PIN = A0;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 4000) {}
  analogReadResolution(12);
}

void loop() {
  // 1) Poll the pin as a digital input for 40 ms and timestamp every edge.
  pinMode(PIN, INPUT);
  uint32_t edges[96];
  uint8_t levels[96];
  int n = 0, last = digitalRead(PIN);
  const uint32_t start = micros();
  uint32_t polls = 0;
  while (micros() - start < 40000 && n < 96) {
    const int v = digitalRead(PIN);
    ++polls;
    if (v != last) { edges[n] = micros(); levels[n] = v; ++n; last = v; }
  }
  const uint32_t pollUs = (micros() - start) / (polls ? polls : 1);

  // 2) Analog statistics over 1500 conversions.
  uint32_t t0 = micros();
  int lo = 4095, hi = 0;
  uint32_t sum = 0;
  for (int i = 0; i < 1500; ++i) {
    const int a = analogRead(PIN);
    sum += a; if (a < lo) lo = a; if (a > hi) hi = a;
  }
  const uint32_t perSample = (micros() - t0) / 1500;

  Serial.print("DIGITAL polls="); Serial.print(polls);
  Serial.print(" us_per_poll~"); Serial.print(pollUs);
  Serial.print(" edges="); Serial.print(n);
  Serial.print(" level_now="); Serial.println(last);
  uint32_t rise0 = 0, risePrev = 0;
  for (int i = 0; i < n; ++i) {
    if (levels[i]) {
      if (risePrev) { Serial.print("  period_us="); Serial.print(edges[i] - risePrev); }
      risePrev = edges[i]; rise0 = edges[i];
    } else if (rise0) {
      Serial.print("  high_us="); Serial.println(edges[i] - rise0);
    }
  }
  Serial.print("ANALOG min="); Serial.print(lo); Serial.print(" max="); Serial.print(hi);
  Serial.print(" mean="); Serial.print(sum / 1500); Serial.print(" us_per_conversion~"); Serial.println(perSample);
  Serial.println("----");
  delay(1500);
}
