#pragma once
#include <Arduino.h>

// MCU names, not Arduino D-numbers. See WIRING.md for physical header pins.
constexpr int AXES = 3;
constexpr uint32_t CONSOLE_BAUD = 115200;
// Internal pulls plus the encoder board's own. Axis 1 ran error-free at
// 400 kHz and 1 MHz with the motor driven (2026-11-03); 400 kHz keeps margin.
// I2CHZ n 100000 falls back per axis if a longer harness is marginal.
constexpr bool USE_INTERNAL_I2C_PULLUPS = true;
constexpr uint32_t I2C_CLOCK_HZ = 400000;
// STM32 Wire's HAL transfer timeout is set globally with I2C_TIMEOUT_TICK=2
// in platformio.ini; Stream::setTimeout() does not control I2C transfers.
// Teensy 4 Wire has fixed 16-50 ms stuck-bus timeouts and fails fast on NACK.
constexpr uint32_t COMMAND_TIMEOUT_MS = 1000;
// A TARGET carrying a rate is extrapolated at most this long (about three
// missed 30 fps vision updates), then held.
constexpr uint32_t TARGET_EXTRAPOLATE_MS = 100;
// q-axis voltage caps are per axis (AXIS_CONTINUOUS_V for ENABLE and untimed
// holds, AXIS_BURST_V for timed TEST bursts), set in each board section by the
// motor on that axis. They are NOT measured current limits. FIT1036: DFRobot's
// example runs it at 6 V; 7.2 ohm gives roughly 0.8-1.7 A at a 6 V stall
// (rated 0.65 A @ 12 V). GM5208-12: 15.2 ohm, rated 1 A at 20 V, so 10 V.
// Calibration sweep voltage caps (AXIS_ALIGN_V) are per axis too: a joint
// lifting an off-center load needs more than 3 V to follow the sweep.
constexpr float HARD_VELOCITY_LIMIT = 80.0f; // rad/s mechanical; about 764 RPM

// Encoder per axis. AS5600_I2C uses that axis's SDA/SCL bus; AS5048_PWM reads
// the AS5048 PWM output (3-lead cable) on ENCODER_PWM_PINS.
enum class EncoderKind : uint8_t { AS5600_I2C, AS5048_PWM };

#if defined(ARDUINO_ARCH_STM32)
constexpr const char* FIRMWARE_BOARD = "NUCLEO_H753ZI";
constexpr int PWM_PINS[AXES][3] = {
    {PE9, PE11, PE13}, {PC6, PC7, PC8}, {PD12, PD13, PD14}
};
constexpr int ENABLE_PINS[AXES] = {PG2, PG3, PD4};
constexpr int ENCODER_SDA_PINS[AXES] = {PB9, PF0, PC9};
constexpr int ENCODER_SCL_PINS[AXES] = {PB8, PF1, PA8};
// Axis 2 drives a GM5208-12 whose AS5048A is read over its PWM lead on PA15
// (Zio D20, TIM2_CH1). TIM2 is 32-bit and unused by the motor timers
// (TIM1, TIM3, TIM4); PA15 is 5 V tolerant.
constexpr EncoderKind ENCODER_KINDS[AXES] = {
    EncoderKind::AS5600_I2C, EncoderKind::AS5048_PWM, EncoderKind::AS5600_I2C};
constexpr int ENCODER_PWM_PINS[AXES] = {-1, PA15, -1};
// Axis 1 was nearly silent at 24 kHz in the open- and closed-loop bench checks.
constexpr uint32_t PWM_FREQUENCY_HZ[AXES] = {24000, 25000, 25000};
constexpr float AXIS_CONTINUOUS_V[AXES] = {6.0f, 6.0f, 6.0f};
constexpr float AXIS_BURST_V[AXES] = {8.0f, 8.0f, 8.0f};
constexpr float AXIS_ALIGN_V[AXES] = {3.0f, 3.0f, 3.0f};
constexpr int CONSOLE_RX_PIN = PD9;
constexpr int CONSOLE_TX_PIN = PD8;
#elif defined(ARDUINO_TEENSY40) || defined(ARDUINO_TEENSY41)
// Teensy 4.1 (or 4.0) rig; pins 0-23 sit in the same places on both boards: axis 1 = base and axis 2 = first joint, both GM5208-12 with
// AS5048A PWM leads on pins 14 and 15; axis 3 = second joint, the FIT1036 with
// its AS5600 on Wire (18/19). Phase pins are FlexPWM
// A/B channels with separate submodules per axis (synchronized center-aligned):
//   axis 1: 2,3 = FlexPWM4_2 A/B, 4 = FlexPWM2_0 A
//   axis 2: 5 = FlexPWM2_1 A, 6,9 = FlexPWM2_2 A/B
//   axis 3: 7,8 = FlexPWM1_3 B/A, 22 = FlexPWM4_0 A
// Teensy 4.x I/O is 3.3 V only and NOT 5 V tolerant: power the encoders at 3.3 V.
// Wiring diagram: docs/teensy41-wiring.html.
#if defined(ARDUINO_TEENSY41)
constexpr const char* FIRMWARE_BOARD = "TEENSY41";
#else
constexpr const char* FIRMWARE_BOARD = "TEENSY40";
#endif
constexpr int PWM_PINS[AXES][3] = {{2, 3, 4}, {5, 6, 9}, {7, 8, 22}};
constexpr int ENABLE_PINS[AXES] = {10, 11, 12};
constexpr int ENCODER_SDA_PINS[AXES] = {17, 25, 18}; // only axis 3 (Wire) is used
constexpr int ENCODER_SCL_PINS[AXES] = {16, 24, 19};
constexpr EncoderKind ENCODER_KINDS[AXES] = {
    EncoderKind::AS5048_PWM, EncoderKind::AS5048_PWM, EncoderKind::AS5600_I2C};
constexpr int ENCODER_PWM_PINS[AXES] = {14, 15, -1};
// One carrier for all axes, above hearing. The axes share the 20 V supply, so
// different carriers (24 vs 25 kHz) can beat at an audible difference tone.
// The SimpleFOC Mini (DRV8313) handles up to 250 kHz.
constexpr uint32_t PWM_FREQUENCY_HZ[AXES] = {25000, 25000, 25000};
// GM5208 base: 10 V continuous / 11 V bursts (a 20 V supply gives 11.5 V of
// headroom in FULL mode). Axis 2 carries the camera arm: raised to the full
// 11.5 V on 2026-12-04 (0.76 A in 15.2 ohm, under the 1 A rating; watch its
// temperature on long holds). The FIT1036 on axis 3 keeps 6 V / 8 V.
constexpr float AXIS_CONTINUOUS_V[AXES] = {10.0f, 11.5f, 6.0f};
constexpr float AXIS_BURST_V[AXES] = {11.0f, 11.5f, 8.0f};
// Axis 2 lifts an angled, off-center fixture: at 3 V its calibration sweep
// moved 14 deg of the 51 commanded (2026-12-03).
constexpr float AXIS_ALIGN_V[AXES] = {6.0f, 8.0f, 3.0f};
#else
#error "Supported boards: NUCLEO-H753ZI, Teensy 4.0 and Teensy 4.1"
#endif

