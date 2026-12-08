# Low-latency vision and correction gain 0.45: the standard since 2026-11-16

`bash run_live.sh tuned` (or `bash scripts/nano_live.sh` from the laptop) now runs:

- **Low-latency vision:** GPU letterbox, tracking between detections and the 256x256 crop engine on the
  720p fast path (`TOAD_GPU_PREPROCESS=1 TOAD_TRACK_BETWEEN=1 TOAD_CROP_ENGINE_SIZE=256x256`).
- **Correction gain 0.45** (`TOAD_PAN_CORRECTION_GAIN=0.45`), with the rest of the 2026-11-14 planner
  fixes unchanged: 1.5 deg dead zone with gain 0.05, stop cut 3 sigma, rate withheld for 5 updates after
  a filter restart, hold on loss, threshold 0.35, detected capture lead, motor PID 1.0 / 1.0 / 20.

The previous standard (plain fast-path vision, gain 0.7) is kept as `run_live.sh tuned-nov14`. Any
`TOAD_*` variable you set still overrides the preset, for example
`TOAD_PAN_CORRECTION_GAIN=0.55 bash scripts/nano_live.sh`.

**Why 0.45:** the priority is the least shaking and the fewest motor reversals, not the tightest
centring. 0.45 is the highest gain whose shaking and reversals stayed at the low-gain level in the
step-and-hold sweep. Higher gains centre a moving ball better, but shake more.

## 1. Latency A/B (motor off, ball moved by hand)

Three 35 s `detect` runs on the Nano, one after another, with the same hand motion. Records:
`gh5-live-20261105T233503Z` (A), `…233611Z` (B), `…233718Z` (C).

| Run | Rows/s | Detections/s | Frame read to ball position, p50 / p90 | Ball lost |
| --- | --- | --- | --- | --- |
| A: plain fast path (old `tuned` vision) | 25.8 | 25.8 | 79 / 88 ms | 0% |
| B: + GPU letterbox + tracking between detections | 49.7 | 18.7 | 6.9 / 11.0 ms | 0% |
| C: B + 256x256 crop engine | 50.3 | 26.2 | 7.0 / 11.3 ms | 0% |

- In B the ball moved faster than 200 px/s in 20% of the rows (up to about 1500 px/s). Each detection
  corrected the tracker by 0.4 / 2.7 / 9.1 px (p50 / p90 / p99) on a ball about 140 px wide.
- In C the ball was nearly still, so C shows only that the crop engine keeps the latency and restores the
  detection rate.
- Exposure to a usable ball position falls from about 200 ms to about 125 ms: the GH5 -> HDMI -> capture
  card chain (fitted lead 85-95 ms) and the driver-to-read time (34 ms, mostly MJPEG decode) are the same
  in all runs. Below about 120 ms needs a different camera (a low-latency camera directly on the Nano).
- The motor itself follows the set point about 40 ms later (position vs position; the STM32's reported
  speed looks 60 ms late because of its 20 ms velocity filter). Not changed yet.

## 2. Gain sweeps (motor on, low-latency vision)

`TOAD_PAN_GAIN_SCHEDULE` steps the correction gain within one run (20 s per step, the first 2 s of each
step skipped); `python3 deploy/jetson_nano/gain_sweep.py <record>` scores each step:

- **off-centre:** |ball offset from the image centre| in degrees, on frames with the ball found;
- **on target:** share of frames with the ball found and within 2 deg of centre;
- **shaking:** rms of the motor angle about its own 0.25 s moving average (fast back-and-forth,
  ignoring the slow motion of following the hand);
- **reversals:** motor direction changes per second (above 5 deg/s). Following a hand that swings
  back and forth about every two seconds accounts for about 1 per second.

### Sweep 1: continuous swinging (`gh5-live-20261105T235441Z`)

Gains 0.15 to 0.65 and back, 20 s each. The ball was swung back and forth continuously, about ±12 deg
every 2 s (median 19-22 deg/s), with no holds. Pooled over both passes (0.65: one step only):

| Gain | On target | Median off-centre | Rms off-centre | Shaking | Reversals/s |
| --- | --- | --- | --- | --- | --- |
| 0.15 | 9% | 9.1 deg | 10.0 deg | 0.28 deg | 1.0 |
| 0.25 | 11% | 8.0 deg | 9.4 deg | 0.43 deg | 1.2 |
| 0.35 | 15% | 6.4 deg | 8.6 deg | 0.52 deg | 1.2 |
| **0.45** | 18% | 5.9 deg | 8.1 deg | 0.73 deg | 2.4 |
| 0.55 | 19% | 5.7 deg | 7.8 deg | 0.69 deg | 2.0 |
| 0.65 | 24% | 4.9 deg | 6.9 deg | 0.97 deg | 4.3 |

The remaining error is mostly delay: at the swing's fastest point (about 38 deg/s), about 190 ms of total
delay puts the camera about 7 deg behind, whatever the gain.

### Sweep 2: steps with holds (`gh5-live-20261106T000333Z`)

Gains 0.35, 0.45, 0.55, 0.65, 0.55, 0.45, 0.35, 20 s each. The ball was moved in ±12 deg steps with holds.
Steps 1-4 (the sweep up; ball found 89-99%, similar hand speed, median 5-6 deg/s):

| Gain | Found | On target | Median off-centre | Rms off-centre | Shaking | Reversals/s |
| --- | --- | --- | --- | --- | --- | --- |
| 0.35 | 99% | 49% | 2.1 deg | 5.6 deg | 0.26 deg | 0.4 |
| **0.45** | 99% | 49% | 2.0 deg | 5.4 deg | 0.29 deg | 0.4 |
| 0.55 | 89% | 39% | 2.4 deg | 5.4 deg | 0.45 deg | 1.1 |
| 0.65 | 94% | 59% | 1.1 deg | 5.0 deg | 0.40 deg | 1.3 |

- **Still ball:** during holds of at least 1 s, every gain from 0.35 to 0.65 was steady: shaking
  0.03-0.04 deg, no reversals. The still-ball jitter seen with the plain vision chain did not appear.
- **Down-sweep excluded:** in steps 5-7 the detector lost the ball during holds (found 78%, 66%, 44%; best
  score about 0 while held at the ends of a swing, found again as soon as it moved). Not explained yet
  (hand over the ball, or partly out of frame?).
- **Dead zone:** at each hold the pan settled about 1 deg short of the ball (the 1.5 deg dead zone closes
  small errors only at gain 0.05). Worth a short test of `TOAD_PAN_CORRECTION_DEADBAND_DEG=0.75` now
  that the still-ball jitter is gone.

### Earlier, plain vision (for comparison)

- Gain 0.7 (`gh5-live-20261105T231719Z`): after a fast move the pan rang at 3.7 Hz, ±5 deg, with the
  ball still. The motor followed its set point (11.5 vs 10.8 deg peak to peak, 60 ms later); the planner
  itself oscillated, because about 40% of the camera's own motion leaked into the ball estimate and the
  loop delay was about 210 ms.
- Gain 1.0 oscillated at about 3 Hz (README component table).

## Choosing another gain

- **0.35** if shaking during fast continuous swings matters more: sweep 1 doubled the reversals from
  0.35 to 0.45 (1.2 to 2.4 per second), while sweep 2 showed no difference.
- **0.55-0.65** if centring a moving ball matters more: about 1 deg closer to centre, with 1.1-1.3
  reversals per second in sweep 2 and 2.0-4.3 in sweep 1. 0.65 looked like the onset of ringing in
  sweep 1.
- A new sweep: `TOAD_PAN_GAIN_SCHEDULE=0.35,0.45,0.55 TOAD_PAN_GAIN_STEP_S=20 bash scripts/nano_live.sh`,
  then `python3 deploy/jetson_nano/gain_sweep.py ~/Downloads/gh5_runs/records/<record>.jsonl`.
