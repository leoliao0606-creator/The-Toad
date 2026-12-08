# UnoR4Bench: GM5208 single-motor test bench

UNO R4 WiFi -> SimpleFOC Mini (DRV8313) -> iFlight GM5208-12 with AS5048A (PWM output).

## Wiring

| R4 pin | Goes to | Note |
|---|---|---|
| D9 | Mini IN1 | GPT channels differ per phase (required by the Renesas driver) |
| D10 | Mini IN2 | |
| D11 | Mini IN3 | |
| D12 | Mini EN | firmware holds it low until a test runs |
| **D2** | encoder **white** (PWM) | **not A0**: A0 is analog-only on the RA4M1 and cannot time pulses |
| 5V | encoder red | |
| GND | encoder black, Mini GND | common ground with the motor supply's negative |

Motor supply: 8-21 V into the Mini (the motor is rated 3-5S). Tell the software what you use with `--supply`.

## Build / flash

```powershell
python tools/pio_local.py run -e uno_r4_wifi --target upload --upload-port COM3
```
(Uses the PlatformIO install in `../Stm32H7Driver/.tools/python`.) Serial: 115200, line commands; `INFO` lists everything.

## Bench software

```powershell
python r4_bench.py probe                                # encoder + board check, nothing moves
python r4_bench.py calibrate --supply 12                # alignment + one-turn linearity sweep, saved to EEPROM
python r4_bench.py speed --supply 12                    # max speed and back-EMF constant (sets KE)
python r4_bench.py pid --supply 12                      # step-response gain sweep, applies the best
python r4_bench.py osc --supply 12 --deg 360 --cycles 5 # 360 deg back and forth
python r4_bench.py hold --supply 12                     # stiffness vs voltage (twist by hand)
python r4_bench.py hold --supply 12 --mass-g 500 --arm-mm 100   # measured holding torque
```

Results: `logs/<test>-<time>/samples.csv` and `result.json`. Ctrl-C or any error sends ESTOP.

**Peak torque.** The phase-voltage cap defaults to supply/sqrt(3), the most the driver can apply; at 21 V that is 12.1 V,
about 0.55 N*m by the model 1.5*Ke*V/R (Ke 0.23, R 7.6 ohm per phase; measure yours). Stall current at that
voltage is ~1.6 A, ~29 W in the windings: the firmware trips above 40 W or after a 250 J heat budget (4 W cooling), so
a full-voltage stall lasts about 10 s before the thermal trip (raise with `THERMAL <budget_j> <cool_w>` if the motor stays cool). Use `--vmax` to test lower.

## Safety in the firmware

Supply capped at 21 V; phase voltage capped at supply/sqrt(3); every motion is a device-timed TEST with travel and
speed trips; 1 s heartbeat (the host pings every 250 ms); encoder stale >6 ms -> SENSOR fault; thermal model; watchdog.

## Notes

- UNO R4 WiFi `Serial` is a UART to the ESP32-S3 bridge, and back-to-back writes drop bytes. The firmware therefore
  queues output and sends one byte every 100 us (`flushReplies`). Don't replace this with direct `Serial.print`.
- `tests/`: `python -m unittest discover tests` checks the analysis maths (no hardware).
- `diag/`: standalone pin probe and serial echo sketches (`-e a0_probe`, `-e echo`).
