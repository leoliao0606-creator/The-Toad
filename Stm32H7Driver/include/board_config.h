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
constexpr uint32_t COMMAND_TIMEOUT_MS = 1000;
// A TARGET carrying a rate is extrapolated at most this long (about three
// missed 30 fps vision updates), then held.
constexpr uint32_t TARGET_EXTRAPOLATE_MS = 100;
// Axis 1 was nearly silent at 24 kHz in the open- and closed-loop bench checks.
constexpr uint32_t PWM_FREQUENCY_HZ[AXES] = {24000, 25000, 25000};
constexpr float HARD_VOLTAGE_LIMIT = 5.0f;  // Extended TEST bursts; NOT measured current limiting.
constexpr float HARD_VELOCITY_LIMIT = 80.0f; // rad/s mechanical; about 764 RPM

constexpr int PWM_PINS[AXES][3] = {
    {PE9, PE11, PE13}, {PC6, PC7, PC8}, {PD12, PD13, PD14}
};
constexpr int ENABLE_PINS[AXES] = {PG2, PG3, PD4};
constexpr int ENCODER_SDA_PINS[AXES] = {PB9, PF0, PC9};
constexpr int ENCODER_SCL_PINS[AXES] = {PB8, PF1, PA8};
constexpr int CONSOLE_RX_PIN = PD9;
constexpr int CONSOLE_TX_PIN = PD8;

