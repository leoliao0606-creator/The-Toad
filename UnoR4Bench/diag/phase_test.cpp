// Field-hold test through SimpleFOC's setPhaseVoltage (SVPWM, centered), 5 V.
// Steps the field through 12 electrical angles (one electrical turn), holding
// each 2 s, logging the AS5048A angle. Run 1 writes each angle once; run 2
// rewrites the same angle continuously, as a motor loop does. If run 2 is
// worse than run 1, repeated duty updates are what break the drive.
#include <Arduino.h>
#include <SimpleFOC.h>

BLDCMotor motor(7);
BLDCDriver3PWM driver(9, 10, 11, 12);

static volatile uint32_t riseUs = 0, fallUs = 0, period = 0, high = 0;
static void isr() {
  const uint32_t t = micros();
  if (digitalRead(2)) { if (riseUs && fallUs > riseUs) { period = t - riseUs; high = fallUs - riseUs; } riseUs = t; }
  else fallUs = t;
}
static float encDeg() {
  noInterrupts(); const uint32_t p = period, h = high; interrupts();
  return p ? (h * 4119.0f / p - 16.0f) * 360.0f / 4096.0f : -1;
}
static void slowPrint(const char* s) { for (; *s; ++s) { Serial.write(uint8_t(*s)); delayMicroseconds(120); } }

static void sweep(bool continuous) {
  slowPrint(continuous ? "== continuous rewrite\r\n" : "== single write\r\n");
  motor.enable();
  for (int k = 0; k <= 12; ++k) {
    const float el = _3PI_2 + _2PI * k / 12.0f;
    motor.setPhaseVoltage(5, 0, _normalizeAngle(el));
    double sum = 0; int n = 0; float lo = 999, hi = -999;
    const uint32_t t0 = millis();
    while (millis() - t0 < 2000) {
      if (continuous) motor.setPhaseVoltage(5, 0, _normalizeAngle(el));
      if (millis() - t0 > 1300) {
        static uint32_t last = 0;
        if (micros() - last > 2000) { last = micros(); const float e = encDeg(); sum += e; ++n; lo = fminf(lo, e); hi = fmaxf(hi, e); }
      }
    }
    char line[80];
    snprintf(line, sizeof line, "el %5.0f deg -> enc %6.1f (spread %.1f)\r\n", k * 30.0f, sum / n, hi - lo);
    slowPrint(line);
  }
  motor.disable();
  delay(1500);
}

void setup() {
  Serial.begin(115200);
  pinMode(2, INPUT); attachInterrupt(digitalPinToInterrupt(2), isr, CHANGE);
  driver.voltage_power_supply = 20;
  driver.voltage_limit = 20;
  driver.pwm_frequency = 25000;
  driver.init();
  motor.linkDriver(&driver);
  motor.voltage_limit = 6;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.controller = MotionControlType::velocity_openloop;
  motor.init();
  motor.disable();
  delay(1500);
  sweep(false);
  sweep(true);
  slowPrint("PHASE done\r\n");
}

void loop() { delay(100); }
