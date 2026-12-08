#pragma once
#include <Arduino.h>

// Hardware: UNO R4 WiFi -> SimpleFOC Mini v1 (DRV8313) -> iFlight GM5208-12 with AS5048A.
constexpr int PIN_IN1 = 9;     // Mini IN1 (GPT7 B)
constexpr int PIN_IN2 = 10;    // Mini IN2 (GPT2 A)
constexpr int PIN_IN3 = 11;    // Mini IN3 (GPT6 A): three different timer channels
constexpr int PIN_EN = 12;     // Mini EN
// AS5048A PWM lead. A0 is analog-only on the RA4M1 (no pulse capture, no external
// interrupt), so the white wire goes to D2 (IRQ1). D3 (IRQ0) also works.
constexpr int PIN_ENC = 2;

constexpr int POLE_PAIRS = 7;                  // 12N14P
constexpr uint32_t PWM_HZ = 25000;

// Voltage: the motor is rated for 3-5S (iFlight lists 20 V test conditions).
// The bus can never be configured above 5S, and phase voltage is limited to
// what SVPWM can deliver from that bus (bus / sqrt(3)).
constexpr float RATED_MAX_SUPPLY_V = 21.0f;
constexpr float DEFAULT_SUPPLY_V = 12.0f;
constexpr float SQRT3_INV = 0.5773502692f;
constexpr float MAX_SPEED_CAP = 60.0f;         // rad/s, position-move speed cap
constexpr float MAX_ALIGN_V = 12.2f;           // also limited to supply/sqrt(3) at run time

// Electrical constants for the thermal/torque estimate. Defaults come from the
// seller's listing (15.2 ohm internal resistance, assumed line-to-line, and a
// 456-504 rpm no-load speed at 20 V); RES / KE update them from measurements.
constexpr float DEFAULT_PHASE_OHMS = 7.6f;
constexpr float DEFAULT_KE = 0.23f;            // V per (rad/s) per phase, peak
constexpr float MAX_POWER_W = 40.0f;           // listing: maximum power <= 40 W (0.5 s average)
constexpr float MAX_POWER_PEAK_W = 80.0f;      // instant backstop
constexpr float POWER_AVG_S = 0.5f;
constexpr float DEFAULT_HEAT_BUDGET_J = 250.0f;
constexpr float DEFAULT_COOL_W = 4.0f;

constexpr uint32_t HEARTBEAT_MS = 1000;
constexpr uint32_t STALE_FRAME_US = 6000;      // ~6 missed 1.1 kHz frames
constexpr float WRAP_ZONE_COUNTS = 60.0f;      // ~5 deg each side of the 0/4095 wrap
constexpr uint32_t WRAP_STALE_US = 1500000;    // allowed gap while in that zone (a rotor can rest there)
constexpr float MAX_FRAME_JUMP_RAD = 0.35f;    // >300 rad/s between 0.9 ms frames = misread
constexpr uint32_t MAX_TEST_MS = 120000;
constexpr float SENSOR_DT_DEFAULT = 0.005f;    // velocity estimator window
constexpr int FIRMWARE_VERSION = 1;
