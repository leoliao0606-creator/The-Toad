// Static meter test for the SimpleFOC Mini outputs (motor disconnected).
// Serial commands (115200):
//   S a b c   hold average volts a/b/c on OUT1/OUT2/OUT3 (from SUPPLY_V), EN high
//   X         all outputs 0, EN low
// Drives nothing until told; turns everything off after 5 min without a command.
#include <Arduino.h>
#include <SimpleFOC.h>

constexpr float SUPPLY_V = 20.0f;
BLDCDriver3PWM driver(9, 10, 11, 12);
static uint32_t lastCmd = 0;
static bool on = false;

static void slowPrint(const char* s) { for (; *s; ++s) { Serial.write(uint8_t(*s)); delayMicroseconds(120); } }

static void off() {
  driver.setPwm(0, 0, 0);
  driver.disable();
  digitalWrite(LED_BUILTIN, LOW);
  on = false;
}

void setup() {
  Serial.begin(115200);
  pinMode(LED_BUILTIN, OUTPUT);
  driver.voltage_power_supply = SUPPLY_V;
  driver.voltage_limit = SUPPLY_V;
  driver.pwm_frequency = 25000;
  driver.init();
  off();
  slowPrint("METER ready\r\n");
}

void loop() {
  static char buf[48];
  static size_t len = 0;
  while (Serial.available()) {
    const char ch = char(Serial.read());
    if (ch != '\n' && ch != '\r') { if (len < sizeof buf - 1) buf[len++] = ch; continue; }
    if (!len) continue;
    buf[len] = 0; len = 0;
    lastCmd = millis();
    // strtof, not sscanf("%f"): newlib-nano's scanf has no float support by default.
    char* p = buf + 1;
    char* e1; char* e2; char* e3;
    const float a = strtof(p, &e1), b = strtof(e1, &e2), c = strtof(e2, &e3);
    const bool parsed = e1 != p && e2 != e1 && e3 != e2;
    if (buf[0] == 'S' && parsed &&
        a >= 0 && b >= 0 && c >= 0 && a <= SUPPLY_V && b <= SUPPLY_V && c <= SUPPLY_V) {
      driver.enable();
      driver.setPwm(a, b, c);
      digitalWrite(LED_BUILTIN, HIGH);
      on = true;
      char line[64]; snprintf(line, sizeof line, "OK S %.1f %.1f %.1f\r\n", a, b, c); slowPrint(line);
    } else if (buf[0] == 'X') {
      off();
      slowPrint("OK X\r\n");
    } else {
      slowPrint("ERR\r\n");
    }
  }
  if (on && millis() - lastCmd > 300000) off();
}
