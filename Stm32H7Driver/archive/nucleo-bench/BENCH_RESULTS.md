# Axis 1 commissioning results

## Later firmware-8 open-loop observation

At 1.0 V excitation with SVPWM, the AS5600 measured 359.7803 degrees (0.99939
turns) during one commanded open-loop revolution. It served only as an observer,
without encoder-based commutation or PID. All 499 telemetry records passed
sequence, sensor-policy and I2C checks. This confirms a full rotation according
to the encoder; weak-field status still applies and physical accuracy was not
independently measured. The motor was disabled under ESTOP afterward.

Trace: logs/open-encoder-observer-20261102-184953/telemetry.csv.
Summary: logs/open-encoder-observer-20261102-184953/result.json.

**Historical firmware-6 measurements.** Later flashes reset the RAM profile and
calibration described below. Firmware 8 now uses SVPWM and a half-supply driver
ceiling; the old gains are not validated for that configuration. Current open-loop
test protocol is recorded under logs/firmware8-open/ and in VALIDATION.md.

Firmware 6 was built, flashed, verified and exercised through COM4. Axis 1 was
tested; axes 2/3 were kept disabled. The final state is ESTOP, all axes disabled.
The tested gains are installed in RAM and disappear on reboot/flash.

## Selected profile

```text
PID 1 VEL 0.8 0.4 0 50
PID 1 POS 8 0 0 0
FILTER 1 0.02
SENSOR_DT 1 0.002
LIMIT 1 1.0 0.5 1.0
```

Supply configuration: 12 V, 11 pole pairs. Weak-field override remains ON for
axis 1, explicitly accepted during this session. It defaults OFF after reset.

## Recorded checks

| Check | Result |
|---|---|
| Disabled encoder position noise | 0.003068 rad peak-to-peak, about 0.176 degrees |
| Selected +0.06 rad step/return | Terminal error <=0.008152 rad, about 0.467 degrees |
| Independent -0.06 rad step/return | Terminal error <=0.005983 rad, about 0.343 degrees |
| Independent +0.1 rad step/return | Terminal error <=0.007501 rad, about 0.430 degrees |
| Independent -0.1 rad step/return | Terminal error <=0.007517 rad, about 0.431 degrees |
| Near-stationary 5 s hold | Total position excursion 0.004602 rad, about 0.264 degrees |
| Lost-heartbeat response | Disabled after 1000 ms; stayed disabled for the next 1100 ms observed |
| Trial range checks | Oversize displacement request and excessive duration rejected |
| Communications during accepted traces | No I2C errors, sequence gaps or dropped output |

Terminal errors are the largest absolute **mean error over the final ten samples**
of evaluated position plateaus, measured by the control encoder. They are not
independent measurements of physical shaft accuracy. Position trials include a
step and a return in the stated total duration, rather than a 5 s dwell at each
target. The operator described small or hesitant movement during development.

The initial P=1.2 velocity trial oscillated, and the search stopped/reset gains.
P<=0.8 was used thereafter. At the selected gains, velocity-test tracking RMS
error was still 0.1411 rad/s at +/-0.25 rad/s; velocity accuracy and smoothness
need further work for demanding applications. Position tests improved markedly
over the initial P_velocity=0.2, P_position=2 settings, with no detected sustained
oscillation in accepted traces. This does not establish stability at other loads.

## Evidence

- `logs/axis1-tune-settling/result.json`: final candidate search, evaluation revision 3.
- `logs/axis1-tune-settling/telemetry.csv`: raw candidate traces.
- `logs/axis1-profile-verification/telemetry.csv`: +/-0.1 rad, hold and timeout traces.
- `logs/axis1-profile-verification/verification-review.json`: reviewed verification.
- `logs/axis1-profile-verification/protocol.txt`: actual command/fault responses.

The original verification summary is marked aborted because the harness expected
the label TIMEOUT instead of COMMAND_TIMEOUT. The motor did stop correctly; the
review uses the unmodified telemetry and correct firmware event. The harness
has been corrected. Earlier development summaries used less demanding acceptance
criteria and do not supersede the final revision-3 result.

The weak magnetic-field status is still present. Low stationary noise does not
prove accuracy around a full rotation. No current/temperature measurement,
independent angle reference, loaded tuning or three-axis run was performed.

## Resume a small position test

With the current RAM calibration/profile, reconnect using usb_control.py and:

```text
CLEARSTOP
MODE 1 POS
ZERO 1
ENABLE 1
```

Then issue a target such as `TARGET 1 0.1`. `DISABLE 1` removes motor drive and
`ESTOP` stops/latches all axes. Do not change phase wires or encoder mounting
after calibration. After reboot use the README commissioning commands again.
