// USB write-loss test with and without a pin interrupt running.
#include <Arduino.h>
static volatile uint32_t edges = 0;
static void isr() { ++edges; }
static void burst(int chunk, uint32_t gapUs) {
  static char all[300 * 21];
  int total = 0;
  for (int i = 0; i < 300; ++i) total += snprintf(all + total, 22, "L%04d-0123456789ABC\n", i);
  for (int off = 0; off < total; off += chunk) {
    const int n = (total - off < chunk) ? total - off : chunk;
    Serial.write((const uint8_t*)all + off, n);
    delayMicroseconds(gapUs);
    (void)bool(Serial);
  }
}
void setup() { Serial.begin(115200); pinMode(2, INPUT); }
void loop() {
  (void)bool(Serial);
  while (Serial.available()) {
    const int c = Serial.read();
    if (c == 'a') burst(32, 1000);                       // no interrupt
    else if (c == 'i') { attachInterrupt(digitalPinToInterrupt(2), isr, CHANGE); burst(32, 1000); detachInterrupt(digitalPinToInterrupt(2)); }
  }
}
