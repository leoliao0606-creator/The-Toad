// Dynamic PWM check: updates the three duties continuously (a slowly rotating
// three-phase sine, like a motor loop does) and samples D9/D10/D11 between the
// updates. Measured duty is binned by electrical angle and compared with the
// commanded duty, first through SimpleFOC's setPwm, then by writing the GPT
// compare buffers directly. EN (D12) is held LOW: the Mini's outputs stay off.
#include <Arduino.h>
#include <SimpleFOC.h>
#include "drivers/hardware_specific/renesas/renesas.h"

BLDCDriver3PWM driver(9, 10, 11);
static const int PINS[3] = {9, 10, 11};
constexpr int BINS = 12;
static R_GPT0_Type* gpt[3];
static bool isB[3];
static bool direct = false;

static void writeDirect(float a, float b, float c) {
  const float v[3] = {a, b, c};
  for (int k = 0; k < 3; ++k) {
    const uint32_t per = gpt[k]->GTPR;
    const float d = constrain(v[k] / 20.0f, 0.0f, 1.0f);
    gpt[k]->GTCCR[isB[k] ? 4 : 2] = uint32_t(d * per);  // buffer C (A pin) / E (B pin)
  }
}
static void setOut(float a, float b, float c) { if (direct) writeDirect(a, b, c); else driver.setPwm(a, b, c); }

static void slowPrint(const char* s) { for (; *s; ++s) { Serial.write(uint8_t(*s)); delayMicroseconds(120); } }

static void run(uint32_t updateEveryUs, const char* label) {
  double cmd[3][BINS] = {}, meas[3][BINS] = {};
  uint32_t n[BINS] = {};
  bsp_io_port_pin_t pin[3];
  for (int k = 0; k < 3; ++k) pin[k] = g_pin_cfg[PINS[k]].pin;
  const uint32_t t0 = micros();
  uint32_t lastUpdate = 0;
  float u[3] = {10, 10, 10};
  while (micros() - t0 < 4000000) {
    const uint32_t now = micros() - t0;
    const float theta = _2PI * 0.5f * now * 1e-6f;  // 0.5 Hz electrical
    const int bin = int(fmodf(theta, _2PI) / _2PI * BINS) % BINS;
    if (now - lastUpdate >= updateEveryUs) {
      lastUpdate = now;
      for (int k = 0; k < 3; ++k) u[k] = 10.0f + 6.0f * _sin(theta - k * _2PI / 3);
      setOut(u[0], u[1], u[2]);
    }
    for (int k = 0; k < 3; ++k) { meas[k][bin] += R_BSP_PinRead(pin[k]); cmd[k][bin] += u[k] / 20.0f; }
    ++n[bin];
    // Random 0-63 us pause so samples land uniformly across the 40 us PWM period
    // instead of locking to the update cadence.
    static uint32_t lcg = 12345;
    lcg = lcg * 1664525u + 1013904223u;
    delayMicroseconds((lcg >> 24) & 63);
  }
  char line[160];
  snprintf(line, sizeof line, "== %s (update every %lu us)\r\n", label, (unsigned long)updateEveryUs);
  slowPrint(line);
  float worst = 0;
  for (int b = 0; b < BINS; ++b) {
    int len = snprintf(line, sizeof line, "bin %2d", b);
    for (int k = 0; k < 3; ++k) {
      const float c = cmd[k][b] / n[b], m = meas[k][b] / n[b];
      worst = fmaxf(worst, fabsf(c - m));
      len += snprintf(line + len, sizeof line - len, "  D%d cmd %.3f got %.3f", PINS[k], c, m);
    }
    snprintf(line + len, sizeof line - len, "\r\n");
    slowPrint(line);
  }
  snprintf(line, sizeof line, "worst duty error %.3f\r\n", worst);
  slowPrint(line);
}

void setup() {
  pinMode(12, OUTPUT); digitalWrite(12, LOW);
  Serial.begin(115200);
  driver.voltage_power_supply = 20;
  driver.voltage_limit = 20;
  driver.pwm_frequency = 25000;
  driver.init();
  delay(1500);
  auto* prm = (RenesasHardwareDriverParams*)driver.params;
  char line[160];
  for (int k = 0; k < 3; ++k) {
    gpt[k] = (R_GPT0_Type*)((uint32_t)R_GPT0 + 0x100u * prm->channels[k]);
    isB[k] = (gpt[k]->GTIOR >> 24) & 1;
    snprintf(line, sizeof line, "D%d ch%d %s GTBER=0x%08lx GTUDDTYC=0x%08lx GTPR=%lu\r\n", PINS[k], prm->channels[k],
             isB[k] ? "B" : "A", (unsigned long)gpt[k]->GTBER, (unsigned long)gpt[k]->GTUDDTYC,
             (unsigned long)gpt[k]->GTPR);
    slowPrint(line);
  }
  run(30, "SimpleFOC setPwm, motor-loop rate");
  direct = true;
  for (int k = 0; k < 3; ++k) gpt[k]->GTUDDTYC = gpt[k]->GTUDDTYC & 0x3u;  // clear forced 0/100% duty
  run(30, "direct registers, motor-loop rate");
  slowPrint("DYN done\r\n");
}

void loop() { delay(100); }
