// Measures the PWM SimpleFOC actually puts on D9/D10/D11 by reading the pins'
// input registers while the GPT timers drive them. EN (D12) is held LOW: the
// Mini's outputs stay off and the motor does not move.
#include <Arduino.h>
#include <SimpleFOC.h>
#include "drivers/hardware_specific/renesas/renesas.h"

BLDCDriver3PWM driver(9, 10, 11);  // EN deliberately not given to the driver
static const int PINS[3] = {9, 10, 11};

static void slowPrint(const char* s) {
  for (; *s; ++s) { Serial.write(uint8_t(*s)); delayMicroseconds(120); }
}

static void measure(float ua, float ub, float uc) {
  driver.setPwm(ua, ub, uc);
  delay(20);
  char line[200];
  int n = snprintf(line, sizeof line, "cmd %.1f %.1f %.1f V ->", ua, ub, uc);
  for (int k = 0; k < 3; ++k) {
    const bsp_io_port_pin_t p = g_pin_cfg[PINS[k]].pin;
    uint32_t highs = 0, edges = 0, total = 200000;
    int last = R_BSP_PinRead(p);
    const uint32_t t0 = micros();
    for (uint32_t i = 0; i < total; ++i) {
      const int v = R_BSP_PinRead(p);
      highs += v; edges += (v != last); last = v;
    }
    const uint32_t us = micros() - t0;
    const float freq = edges / 2.0f / (us * 1e-6f);
    if (k == 0) n += snprintf(line + n, sizeof line - n, " [%lu us/200k reads]", (unsigned long)us);
    n += snprintf(line + n, sizeof line - n, "  D%d duty %.3f (want %.3f) f %.0f Hz", PINS[k],
                  highs / float(total), (k == 0 ? ua : k == 1 ? ub : uc) / driver.voltage_power_supply, freq);
  }
  snprintf(line + n, sizeof line - n, "\r\n");
  slowPrint(line);
}

void setup() {
  pinMode(12, OUTPUT); digitalWrite(12, LOW);
  Serial.begin(115200);
  delay(1500);
  driver.voltage_power_supply = 20;
  driver.voltage_limit = 20;
  driver.pwm_frequency = 25000;
  const int ok = driver.init();
  char line[160];
  snprintf(line, sizeof line, "init=%d pclkd=%lu\r\n", ok, (unsigned long)R_FSP_SystemClockHzGet(FSP_PRIV_CLOCK_PCLKD));
  slowPrint(line);
  auto* prm = (RenesasHardwareDriverParams*)driver.params;
  for (int k = 0; k < 3; ++k) {
    const int ch = prm->channels[k];
    R_GPT0_Type* g = (R_GPT0_Type*)((uint32_t)R_GPT0 + 0x100u * ch);
    snprintf(line, sizeof line, "D%d ch=%d GTPR=%lu GTCR=0x%08lx GTIOR=0x%08lx GTCNT=%lu\r\n", PINS[k], ch,
             (unsigned long)g->GTPR, (unsigned long)g->GTCR, (unsigned long)g->GTIOR, (unsigned long)g->GTCNT);
    slowPrint(line);
  }
}

void loop() {
  static int once = 0; if (once++) { delay(1000); return; }
  measure(10, 10, 10);
  measure(2, 10, 18);
  measure(18, 2, 10);
  measure(10, 18, 2);
  measure(0, 0, 0);
  measure(20, 20, 20);
  slowPrint("---\r\n");
  delay(2000);
}
