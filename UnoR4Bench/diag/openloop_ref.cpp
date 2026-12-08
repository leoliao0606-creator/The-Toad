// Reference test: SimpleFOC's stock open-loop velocity mode, nothing custom in the
// drive path. 1 rad/s forward 8 s, back 8 s, at 6 V; logs the AS5048A (D2) so the
// rotor motion can be compared with the commanded angle. 20 V supply assumed.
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

void setup() {
  Serial.begin(115200);
  pinMode(2, INPUT); attachInterrupt(digitalPinToInterrupt(2), isr, CHANGE);
  driver.voltage_power_supply = 20;
  driver.voltage_limit = 20;
  driver.pwm_frequency = 25000;
  driver.init();
  motor.linkDriver(&driver);
  motor.voltage_limit = 6;
  motor.velocity_limit = 5;
  motor.controller = MotionControlType::velocity_openloop;
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.init();
  delay(1500);
  slowPrint("REF start\r\n");
}

void loop() {
  // 6 s at 1 rad/s for each voltage, 1.5 s off between.
  static const float volts[3] = {2.0f, 4.0f, 8.0f};
  static uint32_t t0 = millis(), lastPrint = 0;
  const uint32_t t = millis() - t0, slot = t / 7500, inSlot = t % 7500;
  if (slot >= 3) { motor.disable(); if (slot == 3 && inSlot < 300) slowPrint("REF done\r\n"); delay(300); return; }
  if (inSlot >= 6000) { motor.disable(); return; }
  if (!motor.enabled) { motor.enable(); }
  motor.voltage_limit = volts[slot];
  motor.move(1.0f);
  if (t - lastPrint >= 200) {
    lastPrint = t;
    char line[72];
    snprintf(line, sizeof line, "V %.0f %5lu cmd %8.1f enc %6.1f\r\n", volts[slot], (unsigned long)inSlot,
             motor.shaft_angle * 57.2958f, encDeg());
    slowPrint(line);
  }
}
