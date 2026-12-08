# Wiring

A Teensy 4.1 drives three SimpleFOC Mini v1 boards from a 20 V motor
supply. The diagram with every wire tagged is
[docs/teensy41-wiring.html](docs/teensy41-wiring.html), generated from the
pin table in `include/board_config.h` by
`python tools/make_teensy_wiring.py docs/teensy41-wiring.html`.

## Pins

| Connection | Axis 1 · base | Axis 2 · first joint | Axis 3 · second joint |
|---|---|---|---|
| Motor | GM5208-12 | GM5208-12 | DFRobot FIT1036 (4015) |
| Mini IN1 | 2 | 5 | 7 |
| Mini IN2 | 3 | 6 | 8 |
| Mini IN3 | 4 | 9 | 22 |
| Mini EN | 10 | 11 | 12 |
| Encoder | AS5048A, white PWM lead → 14 | AS5048A, white PWM lead → 15 | AS5600: SDA → 18, SCL → 19 (Wire) |
| Encoder power | red → 3.3 V, black → GND | red → 3.3 V, black → GND | VCC → 3.3 V, GND → GND |

- Each axis's phase pins are FlexPWM channels on their own timer
  submodules, so the three run synchronized center-aligned PWM and never
  share a timer. Carriers: 24 / 25 / 25 kHz, fixed at boot.
- Pins 14 and 15 are GPIO interrupts with pull-downs, so an unplugged
  encoder can't flood the interrupt.
- Free pins: 0, 1, 13 (LED), 16, 17, 20, 21, 23, 24–41.
- The same pin plan builds for a Teensy 4.0 (`.\build.ps1 -Board teensy40`):
  pins 0–23 sit in the same places.

## Power and grounds

- **The Teensy is 3.3 V only and not 5 V tolerant.** Power all three
  encoders from 3.3 V. An AS5048A's PWM output swings to its own supply, so
  one on 5 V can damage pin 14 or 15. The encoders draw about 40 mA in
  total.
- The motor supply (20 V) goes only to the Minis' power inputs. Never to
  the Teensy: leave VIN open; the Teensy runs from USB.
- Tie every Mini's signal-header GND to the Teensy's GND rail. Without it
  the Minis can't read IN or EN and the motors don't move. Keep motor
  return current out of the thin encoder and logic grounds.
- Leave each Mini's 3.3 V pin unconnected: it is the driver chip's own
  regulator output.
- Fit a 10 kΩ pull-down from each Mini EN to GND, so the motors stay off
  while the Teensy boots or is reprogrammed.
- The Teensy 4.1 has two 3.3 V pins and three GNDs. Use them or a
  breadboard rail.
- `CONFIG` must state the real supply (20 V): the firmware turns every
  voltage, caps included, into PWM duty with it. Setup does this from
  `motor_profiles.SUPPLY_V`.

## Axis 3's I2C line

The AS5600 sits about 1.5 m from the Teensy, with the bus running past the
motors on the Teensy's internal 22 kΩ pull-ups. It sees about 3 failed
reads per second with the motors driving (many more while `TONE` plays).
The firmware bridges these by extrapolating from the last good angle and
faults only after 10 ms without a good sample; observed gaps stay under
0.7 ms. To make the line itself clean:

- 2.2–4.7 kΩ pull-ups from SDA (18) and SCL (19) to 3.3 V at the Teensy;
- twist SDA and SCL each with a ground wire, away from the phase leads.

## USB

The Teensy's own USB port is both its power and the serial console:
`COM5` on the bench PC, `/dev/ttyACM0` on Linux (or a stable
`/dev/serial/by-id/...` path). On Linux, add your user to `dialout` if the
port is refused.

## Motors

| | GM5208-12 (axes 1–2) | FIT1036 4015 (axis 3) |
|---|---|---|
| Pole pairs | 7 | 11 |
| Phase resistance | 15.2 Ω | 7.2 Ω (listed) |
| Seller rating | 1 A at 20 V | 0.65 A at 12 V |
| Firmware voltage cap | 10 V (base), 11.5 V (first joint) | 6 V |
| Encoder | AS5048A, PWM lead (~1 kHz frames) | Built-in AS5600, I2C (weak field: needs `ALLOWWEAK 3 ON`) |

- Phase order doesn't matter: calibration finds the direction. After
  changing phase wires, a motor or a magnet, recalibrate that axis
  (`setup_motor(n, profile, recalibrate=True)`). It sweeps the rotor about
  ±50° on a GM5208 and ±33° on the FIT1036.
- Nothing measures current or temperature: the voltage caps are the only
  limit. 11.5 V across 15.2 Ω is about 0.76 A; the FIT1036 draws roughly
  0.8–1.7 A at a 6 V stall. Feel the motors during long holds away from
  rest.
- Don't run a Mini v1 above 35 V. The firmware accepts `CONFIG` 8–30 V.

## Sources

- [SimpleFOC Mini v1 wiring and limits](https://docs.simplefoc.com/mini_v1_connect_hardware)
- [Teensy 4.1 pinout](https://www.pjrc.com/teensy/pinout.html)
- [DFRobot FIT1036 wiki](https://wiki.dfrobot.com/fit1036/)
- [AS5600 datasheet](https://ams-osram.com/products/sensor-solutions/position-sensors/ams-as5600-position-sensor)
- [AS5048A datasheet](https://ams-osram.com/products/sensor-solutions/position-sensors/ams-as5048a-high-resolution-position-sensor)
