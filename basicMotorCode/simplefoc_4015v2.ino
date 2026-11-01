/*
  SimpleFOC position + velocity control
  Motor:   4015 BLDC gimbal motor (11 pole pairs)
  Sensor:  AS5600 (I2C)
  Driver:  SimpleFOC Mini v1.0 (DRV8313, 3-PWM)
  MCU:     Arduino UNO R4 WiFi

  Wiring:
    Mini IN1 -> D9      Mini IN2 -> D5      Mini IN3 -> D6
    Mini EN  -> D8
    Mini GND -> Arduino GND, Mini VIN -> 12 V supply (+)
    AS5600 SDA -> A4 (SDA)   AS5600 SCL -> A5 (SCL)
    AS5600 VCC -> 3.3 V (or 5 V depending on your board), GND -> GND

  Serial Monitor (115200 baud, "Newline" line ending):
    P90     -> go to 90 degrees (position mode)
    P-180   -> go to -180 degrees
    L15     -> set max speed for position moves to 15 rad/s
    S10     -> spin continuously at 10 rad/s (velocity mode)
    S0      -> stop spinning (velocity mode)
    ?       -> print current mode, angle and speed settings

  Notes:
    - Angles are relative to where the shaft was at power-up (0 deg) and are
      multi-turn, so P720 means two full turns forward.
    - Sending P switches to position mode, sending S switches to velocity mode.
*/

#include <SimpleFOC.h>

// ---------- Settings you may need to change ----------
#define POLE_PAIRS      11
#define SUPPLY_VOLTAGE  12.0f  // Voltage of your power supply (V)
#define VOLTAGE_LIMIT   3.0f   // Keep LOW at first to avoid overheating (V)
#define MAX_SPEED       40.0f  // Absolute speed cap (rad/s)
// -----------------------------------------------------

MagneticSensorI2C sensor = MagneticSensorI2C(AS5600_I2C);
BLDCMotor motor = BLDCMotor(POLE_PAIRS);
BLDCDriver3PWM driver = BLDCDriver3PWM(9, 5, 6, 8);

enum Mode { MODE_POSITION, MODE_VELOCITY };
Mode mode = MODE_POSITION;

float target_angle    = 0.0f;   // rad (position mode)
float target_velocity = 0.0f;   // rad/s (velocity mode)
float speed_limit     = 10.0f;  // rad/s, max speed during position moves

Commander command = Commander(Serial);

void setPositionMode() {
  if (mode != MODE_POSITION) {
    motor.controller = MotionControlType::angle;
    motor.velocity_limit = speed_limit;
    mode = MODE_POSITION;
  }
}

void setVelocityMode() {
  if (mode != MODE_VELOCITY) {
    motor.controller = MotionControlType::velocity;
    motor.velocity_limit = MAX_SPEED;
    mode = MODE_VELOCITY;
  }
}

// P<degrees>: move to position
void doPosition(char* cmd) {
  target_angle = atof(cmd) * _PI / 180.0f;
  setPositionMode();
  Serial.print("Position target: ");
  Serial.print(atof(cmd));
  Serial.println(" deg");
}

// L<rad/s>: speed limit for position moves
void doSpeedLimit(char* cmd) {
  float v = fabs(atof(cmd));
  if (v < 0.1f) v = 0.1f;
  if (v > MAX_SPEED) v = MAX_SPEED;
  speed_limit = v;
  if (mode == MODE_POSITION) motor.velocity_limit = speed_limit;
  Serial.print("Position-move speed limit: ");
  Serial.print(speed_limit);
  Serial.println(" rad/s");
}

// S<rad/s>: continuous spin
void doSpin(char* cmd) {
  target_velocity = constrain(atof(cmd), -MAX_SPEED, MAX_SPEED);
  setVelocityMode();
  Serial.print("Spin target: ");
  Serial.print(target_velocity);
  Serial.println(" rad/s");
}

// ?: status
void doStatus(char* cmd) {
  Serial.print("Mode: ");
  Serial.println(mode == MODE_POSITION ? "position" : "velocity");
  Serial.print("Current angle: ");
  Serial.print(motor.shaft_angle * 180.0f / _PI);
  Serial.println(" deg");
  Serial.print("Position target: ");
  Serial.print(target_angle * 180.0f / _PI);
  Serial.println(" deg");
  Serial.print("Spin target: ");
  Serial.print(target_velocity);
  Serial.println(" rad/s");
  Serial.print("Position-move speed limit: ");
  Serial.print(speed_limit);
  Serial.println(" rad/s");
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000) {}
  SimpleFOCDebug::enable(&Serial);

  // --- Sensor ---
  Wire.setClock(400000);
  sensor.init();
  motor.linkSensor(&sensor);

  // --- Driver ---
  driver.voltage_power_supply = SUPPLY_VOLTAGE;
  driver.voltage_limit = SUPPLY_VOLTAGE * 0.5f;
  if (!driver.init()) {
    Serial.println("Driver init failed!");
    return;
  }
  motor.linkDriver(&driver);

  // --- Control config ---
  motor.foc_modulation = FOCModulationType::SpaceVectorPWM;
  motor.controller = MotionControlType::angle;   // start in position mode

  // Velocity loop (inner)
  motor.PID_velocity.P = 0.2f;
  motor.PID_velocity.I = 2.0f;
  motor.PID_velocity.D = 0.0f;
  motor.PID_velocity.output_ramp = 1000;
  motor.LPF_velocity.Tf = 0.01f;

  // Angle loop (outer): output is a velocity, capped by velocity_limit
  motor.P_angle.P = 20.0f;

  motor.voltage_limit = VOLTAGE_LIMIT;
  motor.velocity_limit = speed_limit;

  motor.useMonitoring(Serial);

  if (!motor.init()) {
    Serial.println("Motor init failed!");
    return;
  }
  if (!motor.initFOC()) {
    Serial.println("FOC init failed!");
    return;
  }

  // Hold the current position at startup
  target_angle = motor.shaft_angle;

  command.add('P', doPosition, "position (deg)");
  command.add('L', doSpeedLimit, "speed limit for position moves (rad/s)");
  command.add('S', doSpin, "continuous spin speed (rad/s)");
  command.add('?', doStatus, "status");

  Serial.println("Ready. Commands: P<deg>, L<rad/s>, S<rad/s>, ?");
  _delay(1000);
}

void loop() {
  motor.loopFOC();
  motor.move(mode == MODE_POSITION ? target_angle : target_velocity);
  command.run();
}
