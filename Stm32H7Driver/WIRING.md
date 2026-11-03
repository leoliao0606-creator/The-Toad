# Three-axis wiring: NUCLEO-H753ZI + Mini v1 + AS5600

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

The provided listing says **22 poles / 11 pole pairs**, **4.8 ohm winding phase
resistance**, **12–36 V motor operation**, and up to **4 A**. These are seller
specifications, not measured values. The Mini v1 is a lower-current driver
intended mainly for higher-resistance gimbal motors; this motor can exceed its
capability when stalled or operated at high effort. **Do not use 36 V with a
Mini v1** (its documented maximum is 35 V). This firmware limits configured
bus voltage to 8–30 V and commanded phase voltage to 3 V for bring-up.

The 1 V starting phase-voltage limit and 0.7 V alignment voltage are conservative
starting values, not tuned settings or measured current limits. The firmware
does not measure current or driver temperature and cannot guarantee either.
Verify actual current and temperature, including at stall. A bench supply's
current limit also does not directly limit each phase current.

## Sources

- [ST UM2407, especially Tables 10 and 22](https://www.st.com/resource/en/user_manual/um2407-stm32h7-nucleo144-boards-mb1364-stmicroelectronics.pdf)
- [STM32H753 datasheet, alternate-function tables](https://www.st.com/resource/en/datasheet/stm32h753zi.pdf)
- [AS5600 datasheet](https://www.mouser.com/datasheet/3/5912/1/AS5600_DS000365_5_00.pdf)
- [SimpleFOC Mini v1 wiring and limitations](https://docs.simplefoc.com/mini_v1_connect_hardware)
- [User-provided motor listing](https://www.amazon.com/dp/B0G2LPC1C7)

