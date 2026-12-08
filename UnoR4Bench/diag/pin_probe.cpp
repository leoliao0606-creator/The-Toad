// Encoder lead check: polls D2, D3 and A0 with and without the internal pull-up.
// floating wire -> pull-up reads high; unpowered encoder -> held low either way;
// working encoder -> ~1.1 kHz edges.
#include <Arduino.h>

static void slowPrint(const char* s) {  // R4 WiFi UART bridge drops back-to-back bytes
  for (; *s; ++s) { Serial.write(uint8_t(*s)); delayMicroseconds(120); }
}

static void probe(int pin, const char* name, bool pullup) {
  pinMode(pin, pullup ? INPUT_PULLUP : INPUT);
  delay(5);
  uint32_t edges = 0, highs = 0, polls = 0;
  int last = digitalRead(pin);
  const uint32_t start = micros();
  while (micros() - start < 50000) {
    const int v = digitalRead(pin);
    ++polls; highs += v;
    if (v != last) { ++edges; last = v; }
  }
  char line[96];
  snprintf(line, sizeof line, "%s %s edges_50ms=%lu high_pct=%lu\r\n", name, pullup ? "PULLUP" : "INPUT ",
           (unsigned long)edges, (unsigned long)(100 * highs / polls));
  slowPrint(line);
}

void setup() { Serial.begin(115200); }

void loop() {
  probe(2, "D2", false); probe(2, "D2", true);
  probe(3, "D3", false); probe(3, "D3", true);
  probe(A0, "A0", false); probe(A0, "A0", true);
  pinMode(A0, INPUT);
  char line[48];
  snprintf(line, sizeof line, "A0 analog=%d\r\n---\r\n", analogRead(A0));
  slowPrint(line);
  delay(700);
}
