# Three-axis wiring: NUCLEO-H753ZI + Mini v1 + AS5600

**Pinout graphic:** open [docs/h753-gimbal-pinout.html](docs/h753-gimbal-pinout.html)
in a browser. It is a top view of the Zio headers, laid out from ST UM2407
Figure 16 and Tables 18–22, with every axis 1–3 pin highlighted.
`tools/make_pinout.py` regenerates it.

This allocation uses the MB1364 NUCLEO-H753ZI's CN11/CN12 Morpho headers.
Labels below are MCU port names, not Arduino D numbers. Header pin numbers are
physical pin numbers from ST's UM2407 Table 22. Identify pin 1 on the board;
do not count by orientation from an unverified photo.

## Axis 1 using the top female headers

All connections for axis 1 are also exposed on CN7/CN8/CN10, the ST Zio female
headers on top of the board (male contacts underneath). Use male jumper ends
at these female sockets. These are the same electrical signals as the Morpho
pins below; the firmware pin assignment is unchanged.

| Device signal | Female-header label | MCU signal | Physical header pin |
|---|---|---|---|
| Mini IN1 | D6 | PE9 | CN10-4 |
| Mini IN2 | D5 | PE11 | CN10-6 |
| Mini IN3 | D3 | PE13 | CN10-10 |
| Mini EN | D49 | PG2 | CN8-14 |
| Encoder SCL | D15 / SCL | PB8 | CN7-2 |
| Encoder SDA | D14 / SDA | PB9 | CN7-4 |
| Compatible encoder 3.3 V supply | 3V3 | 3.3 V rail | CN8-7 |
| Encoder and Mini logic GND | GND | Ground | CN8-11 |

D49 is on the Zio extension row. Use the dedicated D14/D15 SDA/SCL contacts;
A4/A5 depend on solder-bridge settings and need not carry I2C by default.
Mini motor-power + and - still connect to the external motor supply.

## Axis 2: GM5208-12 with AS5048A (PWM lead), top female headers

Firmware 13 reads axis 2's encoder from the AS5048A's PWM output, the
3-lead red/black/white cable. Every signal is on the Zio female headers; look
for the D labels printed beside them.

| Device signal | Female-header label | MCU signal | Physical header pin |
|---|---|---|---|
| Mini #2 IN1 | D16 | PC6 (TIM3_CH1) | CN7-1 |
| Mini #2 IN2 | D21 | PC7 (TIM3_CH2) | CN7-11 |
| Mini #2 IN3 | D43 | PC8 (TIM3_CH3) | CN8-2 |
| Mini #2 EN | D50 | PG3 | CN8-16 |
| Encoder white (PWM) | D20 | PA15 (TIM2_CH1) | CN7-9 |
| Encoder red (supply) | 5V | 5 V rail | CN8-9 |
| Encoder black and Mini #2 GND | GND | Ground | CN8-11 or CN8-13 |

- GM5208 phases go to Mini #2's motor outputs. Mini #2's power input
  goes to the same 12 V motor supply as Mini #1, not to the Nucleo.
- PA15 is 5 V tolerant, so the encoder can run on 5 V. Use 3.3 V (CN8-7)
  instead if your encoder board is marked for it.
- Add a 10 kΩ pull-down from Mini #2 EN to GND, as for axis 1.
- `DIAG 2` reports frames, period (about 1000 µs) and the angle. Turn the
  shaft by hand to check it before calibrating. The motor has 7 pole pairs
  (12N14P); `motor_profiles.py` has its starting settings.
- To use an AS5600 on axis 2 instead, set `ENCODER_KINDS[1]` back to
  `AS5600_I2C` in `include/board_config.h` and wire PF0/PF1 below.

## All axes using the male Morpho headers

| Connection | Axis 1 MCU / header pin | Axis 2 MCU / header pin | Axis 3 MCU / header pin |
|---|---|---|---|
| Mini IN1 | PE9 / CN12-52 | PC6 / CN12-4 | PD12 / CN12-43 |
| Mini IN2 | PE11 / CN12-56 | PC7 / CN12-19 | PD13 / CN12-41 |
| Mini IN3 | PE13 / CN12-55 | PC8 / CN12-2 | PD14 / CN12-46 |
| Mini EN | PG2 / CN11-42 | PG3 / CN11-44 | PD4 / CN11-39 |
| AS5600 SCL | PB8 / CN12-3 | PF1 / CN11-51 | PA8 / CN12-23 |
| AS5600 SDA | PB9 / CN12-5 | PF0 / CN11-53 | PC9 / CN12-1 |
| Encoder bus | I2C1 | I2C2 | I2C3 |
| PWM timer options | TIM1 CH1/2/3 | TIM3 or TIM8 CH1/2/3 | TIM4 CH1/2/3 |

The STM32duino/SimpleFOC pin mapper selects a supported timer for each PWM group.
PC6/7/8 can all use TIM3 or TIM8; this project does not reserve either for another
task. All three channels of a motor must have distinct channel numbers.

## Teensy 4.1 alternative

The same firmware builds for a Teensy 4.1 (`.\build.ps1 -Board teensy41
-Flash`). Numbers below are the Teensy pin numbers printed on the board.

| Connection | Axis 1 | Axis 2 | Axis 3 |
|---|---|---|---|
| Mini IN1 | 2 | 5 | 7 |
| Mini IN2 | 3 | 6 | 8 |
| Mini IN3 | 4 | 9 | 28 |
| Mini EN | 10 | 11 | 12 |
| AS5600 SDA | 18 (SDA) | 17 (SDA1) | 25 (SDA2) |
| AS5600 SCL | 19 (SCL) | 16 (SCL1) | 24 (SCL2) |
| Encoder bus | Wire | Wire1 | Wire2 |

- Every phase pin is a FlexPWM A/B channel. Each axis uses its own
  submodules, so SimpleFOC runs synchronized center-aligned PWM and the axes
  never share a timer.
- **Teensy 4.x pins are 3.3 V only and not 5 V tolerant.** The FIT1036
  encoder is 3.3 V, so power it from the Teensy's 3.3 V pin. Connect the
  Teensy GND to the Mini and encoder grounds.
- The I2C pins get the Teensy's internal 22 kΩ pull-ups automatically.
- Keep the 10 kΩ EN pull-downs; the Teensy pins float while it boots or
  reprograms.
- The console is the Teensy's own USB port, which shows up as a USB serial
  COM port. Use that port with `usb_control.py`, the GUI or `GimbalDriver`.
- The PWM carrier is fixed at boot from `PWM_FREQUENCY_HZ`; `PWMHZ` only
  reports it. Saved calibration lives in the Teensy's EEPROM.

## Power and signals

- Connect each Mini's three motor outputs to that axis's three phase wires.
  Leave their order fixed after calibration. Changing phase order or moving the
  encoder/magnet requires recalibration.
- Connect all Mini grounds, encoder grounds, and Nucleo GND together. CN11-19,
  CN11-20, and CN12-9 are example ground pins. Keep motor power return currents
  out of thin encoder/logic ground leads.
- Connect each Mini's power input to a suitable external motor supply, never to
  the Nucleo's 3.3 V or USB 5 V output. Start with a current-limited 12 V supply
  for this motor, if available, and enter the actual measured voltage in CONFIG.
- Use a 3.3 V-compatible supply arrangement for each AS5600 breakout and pull
  SDA/SCL up to **3.3 V**, not 5 V. Follow the actual breakout's supply labels;
  a pin marked VCC may feed a regulator and may not accept 3.3 V correctly.
  Verify encoder connector pin order from its markings, not wire colors.
- Use the Nucleo's 3.3 V rail (CN11-16) for compatible bare/3.3 V encoder boards.
  Do not tie multiple regulator outputs together or rely on Mini v1's small
  3.3 V regulator to power the Nucleo.
- The current firmware enables the MCU's internal SDA/SCL pull-ups on all three
  buses at startup and after CLEAR restarts a bus. Firmware 12 runs I2C at
  400 kHz (axis 1 was error-free at 400 kHz and 1 MHz with the motor driven);
  use `I2CHZ n 100000` for a marginal harness. When adding the planned protoboard,
  fit suitable external pull-ups to 3.3 V. (1 MHz working with only weak internal
  pulls implies the encoder board already carries its own.)
- Add a **10 kohm pull-down from each Mini EN to GND** so resets/unplugging the
  Nucleo keep drivers disabled. Software also drives EN low at startup.
- Mini v1.0 and v1.1 have different connector orders. Use the printed signal
  labels; this table does not imply a physical Mini connector orientation.

## Jetson / PC USB connection

Connect the Jetson's USB-A host port to the Nucleo's **ST-LINK USB connector
(CN1)** with a data-capable cable. The Nucleo's default ST-LINK VCP connects
USART3 TX=PD8 and RX=PD9 internally. Firmware uses 115200 baud, 8N1.
No separate UART wires or USB CDC firmware are needed.

Leave the other USB connector (CN13, user USB) unused. PA8 is allocated to
I2C3 clock. Leave the default ST-LINK serial solder bridges in place, and do
not attach another transmitter to PD9. Power the Nucleo using its normal
ST-LINK USB configuration; motor power is external.

## Motor-specific limits

The motor is DFRobot FIT1036, "4015 BLDC Motor w/ AS5600 Encoder"
([product page](https://www.dfrobot.com/product-3006.html),
[wiki](https://wiki.dfrobot.com/fit1036/)). DFRobot lists:

| Spec | Listed value |
|---|---|
| Pole pairs / slots | 11 / "24N22P" |
| Supply | 12–36 V (rated 12 V / 24 V) |
| Rated current | 0.65 A @ 12 V, 1.4 A @ 24 V; maximum 4 A |
| Rated speed / torque | 610 RPM, 0.15 N·m @ 12 V; 1100 RPM, 0.35 N·m @ 24 V |
| Phase resistance | 7.2 Ω ("winding resistance" separately listed as 4.8 Ω; not stated which is line-to-line) |
| Phase inductance | 2.6 mH |
| KV | 61 |
| Encoder | AS5600, 12-bit, **3.3 V**, I2C default, GH1.25 4-pin |

Bench measurements agree: 11 pole pairs (calibration), and an effective KV of
about 60 in SimpleFOC's convention (q-voltage 0.091 V per rad/s). These remain
seller ratings, not current or thermal measurements on this rig.

The Mini v1 is documented for gimbal motors above 10 Ω, so with this motor the
voltage cap is the only current limit. The firmware allows 6 V continuously,
matching DFRobot's own SimpleFOC example. That is roughly 0.8–1.7 A at a full
stall, against 0.65 A rated at 12 V and the Mini's 5 A absolute maximum. Timed
TEST bursts may reach 8 V. **Do not use 36 V with a Mini v1** (its documented
maximum is 35 V). Configured bus voltage is limited to 8–30 V. The firmware
does not measure current or driver temperature: check motor temperature during
long stalled holds. A bench supply's current limit does not directly limit each
phase current.

## Sources

- [ST UM2407, especially Tables 10 and 22](https://www.st.com/resource/en/user_manual/um2407-stm32h7-nucleo144-boards-mb1364-stmicroelectronics.pdf)
- [STM32H753 datasheet, alternate-function tables](https://www.st.com/resource/en/datasheet/stm32h753zi.pdf)
- [AS5600 datasheet](https://www.mouser.com/datasheet/3/5912/1/AS5600_DS000365_5_00.pdf)
- [SimpleFOC Mini v1 wiring and limitations](https://docs.simplefoc.com/mini_v1_connect_hardware)
- [User-provided motor listing](https://www.amazon.com/dp/B0G2LPC1C7)

