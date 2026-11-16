# Smooth set point: one velocity hump per correction (2026-11-16)

`bash run_live.sh smooth` (from the laptop: `bash scripts/nano_live.sh smooth`) is `tuned` with the per-frame
ramp replaced by a set-point generator. It was built and tuned without the rig, in a closed-loop simulator and
on replays of four recorded Nano runs; the live check is the next step (section 5).

## 1. The problem

On the 2026-11-16 runs the pan jolted several times per correction. The tracking report now counts it:
a *move* is a stretch of velocity in one direction, and a *hump* is a local maximum of |velocity| inside it
that stands out by at least 3 deg/s and 15% of the move's peak (`pan_smoothness.py`). The commanded set point
of `tuned` had one hump in only 15-32% of its moves, up to 9 humps in one move; the motor, which filters a
little, 57-62%.

Each frame, the ramp planner started from the current set point and picked a new velocity,
`0.45 x (predicted ball - set point) / 50 ms`, with nothing carried over from the frame before. About 60-70%
of the frame-to-frame velocity jumps came from the prediction term: the Kalman rate jumped 12.7 deg/s rms
from frame to frame and was projected about 190 ms ahead. Lower Kalman noise settings (0.6 deg / 5) halved
that, but could not make a single hump.

## 2. The generator (`gimbal_bridge.SmoothSetpoint`, `setpoint_mode smooth`)

Frames no longer restart the set point; they only steer a generator that the serial sender samples every
20 ms (`TOAD_PAN_SMOOTH_REFRESH_MS`). On every 2 ms step:

| Stage | What it does | Setting |
| --- | --- | --- |
| reference | the Kalman estimate predicted to the frame's planning time (0.7 of the exposure-to-now horizon), then moving on at the estimated speed for 50 ms and slowing with the Kalman tau (a late frame does not slow it; a stalled vision loop moves it at most speed x 0.17 s) | `TOAD_PAN_SMOOTH_PREDICT=0.7`, `TOAD_PAN_SMOOTH_STEADY_MS=50` |
| rate fade-in | after a filter restart the Kalman rate is withheld for 5 updates, then fades in over 10 instead of switching on | `TOAD_PAN_KALMAN_MIN_UPDATES=5`, `TOAD_PAN_SMOOTH_RATE_FADE=10` |
| play | the estimate must move 0.5 deg against the last direction before the set point follows (backlash). Reversals smaller than 1 deg never reach the motor; inside the band the set point creeps to the ball with a 1 s time constant, so a still ball ends centred | `TOAD_PAN_SMOOTH_PLAY_DEG=0.5`, `TOAD_PAN_SMOOTH_RELAX_MS=1000` |
| speed limit | the reference moves at most 90 deg/s (a re-found ball becomes a ramp, not a jump) | `TOAD_PAN_SMOOTH_MAX_RATE_DEG_S=90` |
| stages | three critically damped first-order stages, output `x3 + lead x (x2 - x3)`; mean delay 170 ms (200 ms before the live sweep) | `TOAD_PAN_SMOOTH_RESPONSE_MS=170`, `TOAD_PAN_SMOOTH_LEAD=1` |
| lost ball | with hold on loss, the reference keeps the decaying prediction for 150 ms after the last usable frame, then stops; the set point eases to a stop (the ramp stopped dead) | `TOAD_PAN_SMOOTH_LOSS_COAST_MS=150` |

**Why it cannot add humps.** The stages convolve the reference with the kernel
`w^3 t e^(-wt) (lead/w + t (1 - lead)/2)`, which for `lead` in [0, 1] is non-negative and log-concave (lead 0:
a gamma kernel of order 3, lead 1: order 2). By Ibragimov's theorem, convolving with a log-concave kernel keeps
a function unimodal. So:

- a reference whose velocity has one hump gives a set point whose velocity has one hump;
- a monotone reference gives a monotone set point, so the set point never overshoots a reference that has
  stopped;
- the velocity and the acceleration are continuous, and the acceleration is at most
  `90 deg/s x w x 0.37` (about 440 deg/s^2 at 170 ms; the ramp reached 1200-2500 deg/s^2 at p99).

Nothing inside the stages is clamped (only the reference speed is limited), so this holds at the limits too.
What can still give two humps is a reference with two: a hand that pushes twice, a ball lost for 0.2-0.3 s in
the middle of a move, or a detection that corrects the ball position by a few degrees in one frame.

The bearing deadband (0.25 deg) and the ramp's 1.5 deg dead zone are not used in this mode: the play band
does their job without their steps.

## 3. Results without the rig

### Closed-loop simulator (`pan_sim.py sim`)

The real planner and the real serial-sender scheduling run against a rig model: 60 fps exposures of which 80%
become rows (17-33 ms apart), the measured delays (92 ms exposure to V4L2 time, 34 ms read, 7 ms vision, OK in
5-12 ms, motor about 40 ms), base-frame noise of 0.03 deg plus 0.003 deg per deg/s of ball speed plus a
correlated tracker error of 0.05 deg, a capture lead 7 ms off (85 assumed, 92 true), a bearing scale 1% off,
and a camera that bends 0.5 deg per 1000 deg/s^2 of motor acceleration. Six scenarios x six seeds (steps with
holds, a sudden stop from constant speed, continuous swings, a random hand, a fast move above the speed limit,
the ball lost while moving and while held):

| | tuned (ramp, gain 0.45) | smooth |
| --- | --- | --- |
| commanded moves with one hump | 0-71% (mostly under 30%) | 100% in all 36 runs |
| worst overshoot past a held ball | 0.09 deg (stops short in the 1.5 deg dead zone) | 0.47 deg |
| motor reversals during holds | 44 in the 36 runs | 0 |
| commanded acceleration, p99 | 595-2278 deg/s^2 | 151-334 deg/s^2 |
| rms ball minus camera | 2.2-10.1 deg | 2.8-14.1 deg (about 1-3 deg more) |

The simulator reproduces the rig: the ramp's mostly-under-30% single-hump moves match the 15-32% measured, and with 4x the
camera flex (2 deg per 1000 deg/s^2) the ramp rings with 7-10 deg overshoot and over 100 reversals per run, as
the rig did at gain 0.7. The smooth set point stays at one hump per move and below 0.6 deg overshoot there.
A capture lead 25 ms off costs both planners about 0.8 deg of overshoot at holds (smooth: a few slow returns),
so the detected lead still matters.

### Replays of recorded Nano runs (`pan_sim.py replay`)

The rows of four 2026-11-05/06 runs fed to the planner at their recorded times, with the recorded motor angles
as feedback. This is open loop: the camera motion in these records is the old ramp's, so its leak into the
ball estimate is worse than the smooth set point would cause.

| Run | ball's own velocity, one hump | tuned, one hump | smooth, one hump | acceleration p99, tuned / smooth | rms error, tuned / smooth (deg) |
| --- | --- | --- | --- | --- | --- |
| `224046Z` (standard, hand) | 92% | 30% | 88% | 1199 / 276 | 4.8 / 6.0 |
| `225132Z` (Kalman 0.6 / 5) | 100% | 15% | 94% | 1653 / 295 | 5.7 / 7.8 |
| `235441Z` (sweep 1, swings) | 98% | 25% | 93% | 2474 / 354 | 8.3 / 11.1 |
| `000333Z` (sweep 2, steps) | 99% | 15% | 96% | 1590 / 298 | 6.3 / 8.4 |

"The ball's own velocity" is the recorded base-frame ball angle, averaged over 80 ms: a move of the hand that
itself has two humps is counted there too. The remaining multi-hump moves are mostly ones where the ball was
lost for 0.2-0.3 s mid-move or a detection corrected it by 2-3 deg.

### Choosing the settings

Sweeps of the response (120-220 ms), the prediction fraction (0.5-1), the shape (lead 0 or 1), the loss
coast, the Kalman noise (0.2/2 to 0.6/5) and the stop cut, in both the simulator and the replays:

- **response:** 120 ms gave 53-67% single-hump moves in the sudden-stop scenario; 150 ms 80-87%; 200 ms 100%
  in the simulator and 88-96% on the replays; 220 ms 90-100% on the replays (no better than the ball itself)
  for 0.3-0.5 deg more rms error. 200 ms was the first default; the live sweep (section 7) moved it to 170 ms.
- **lead 1** (gamma of order 2) had fewer reversals at holds than lead 0 at the same mean delay.
- **prediction 0.7** of the horizon: 1.0 overshot stopping balls more (up to 1.7 deg, with reversals); 0.5
  centred worse for no gain in the simulator.
- **steady 50 ms:** without it, two dropped camera frames (a 67 ms gap) made the reference slow down and catch
  up again, a second hump in the constant-speed scenario (80% single-hump moves instead of 100%).
- **Kalman 0.4 deg / 5** smoothed the reference best; the stop cut (3 sigma) made no difference and stays.

## 4. What changed in the tools

- `gimbal_link.CommandSender` samples a generator every refresh; frames between two refreshes do not send
  extra lines (the next line carries the frame's hand-over time for the latency table). An arrived,
  still generator stops refreshing; its last line has rate 0.
- `pan_smoothness.py`: velocity humps per move. `pan_metrics.py` prints it at the end of every run (commanded and
  motor) and the comparison table has a `1hump%` column; `pan_figure.py` puts it in the figure, whose commanded
  curve now comes from the acknowledged TARGET lines (`<records>.commands.jsonl`), so it is exact for every mode.
- `gain_sweep.py` scores response sweeps (`TOAD_PAN_SMOOTH_RESPONSE_SCHEDULE`) as well as gain sweeps, adds the
  hump columns and recommends the lowest cost among the steps with at least 90% single-hump moves
  (`--min-one-hump`).
- `pan_sim.py`: the simulator and the replay. `tests/test_pan_sim.py`, `tests/test_smooth_setpoint.py` and
  `tests/test_pan_smoothness.py` hold the checks above.

## 5. On the rig

1. **First run, same motion as before:** `bash scripts/nano_live.sh smooth`. Move the ball in steps with holds,
   then swings. At the end the report prints "Velocity humps per move" for the commanded set point and the
   motor; expect 90% or more single-hump commanded moves (tuned: about 30%), and a figure whose velocity
   panels show one smooth hump per correction.
2. **A/B with the standard:** `bash scripts/nano_live.sh tuned`, the same motion, then compare both runs with
   `python3 deploy/jetson_nano/pan_metrics.py ~/Downloads/gh5_runs/records/<tuned>.jsonl ~/Downloads/gh5_runs/records/<smooth>.jsonl`
   (columns `1hump%`, `rev/s`, `rms`).
3. **Response sweep** (about 80 s, move the ball the whole time):
   `TOAD_PAN_SMOOTH_RESPONSE_SCHEDULE=250,200,160,130 TOAD_PAN_GAIN_STEP_S=20 bash scripts/nano_live.sh smooth`,
   then `python3 deploy/jetson_nano/gain_sweep.py ~/Downloads/gh5_runs/records/<record>.jsonl`. Pick the
   shortest response that stays at 90% or more single-hump moves; set it with `TOAD_PAN_SMOOTH_RESPONSE_MS`.
4. **Offline what-if:** `python3 deploy/jetson_nano/pan_sim.py replay ~/Downloads/gh5_runs/records/<record>.jsonl --preset both`
   shows what the other planner would have commanded on the same run; `--set pan_smooth_response_ms=160` tries a
   setting.

If something looks wrong: `bash scripts/nano_live.sh tuned` is unchanged, and every setting above can be
overridden by its `TOAD_*` variable.

## 6. Not done

- The generator runs on the Nano (Python, 2 ms steps, about 1-2% of a core); the board extrapolates each line
  for 20 ms. Moving it into the STM32 firmware (1 kHz) would be smoother still, but changes the firmware.
- Lead 1 lets the acceleration change quickly at the start of a correction (continuous, but with a jump in
  jerk); lead 0 is gentler there and slightly slower to follow.
- A response sweep changes the response mid-run; the velocity can jump a little at the switch.

## 7. Live response sweep (2026-11-16, `gh5-live-20261105T224052Z`)

`TOAD_PAN_SMOOTH_RESPONSE_SCHEDULE=200,170,145,120,100 TOAD_PAN_GAIN_STEP_S=25 bash run_live.sh smooth`, the ball
moved by hand with 5 s pauses. Scored with `gain_sweep.py` (first 2 s of each step skipped); lag = how far the
camera trailed the ball (from the image) divided by the ball's speed, on frames faster than 15 deg/s:

| Response | Commanded moves with one hump | Humps per move | Motor reversals/s | Median off-centre | Hand speed (median) | Lag behind a moving ball |
| --- | --- | --- | --- | --- | --- | --- |
| 200 ms | 100% | 1.00 | 0.6 | 6.3 deg | 15 deg/s | 243 ms |
| **170 ms** | **100%** | **1.00** | 0.7 | 6.4 deg | 16 deg/s | **224 ms** |
| 145 ms | 92% | 1.08 | 0.7 | 3.6 deg | 10 deg/s | 195 ms |
| 120 ms | 90% | 1.10 | 1.0 | 2.2 deg | 8 deg/s | 189 ms |
| 100 ms | 84% | 1.17 | 1.8 | 1.8 deg | 8 deg/s | 164 ms |

170 ms is the fastest response with no multi-hump corrections, although the hand moved about twice as fast
during its step as during the faster ones (whose off-centre numbers are therefore not comparable). It is the
`smooth` default since. For comparison, the old `tuned` ramp trailed a moving ball by 205 ms on
`gh5-live-20261105T224046Z`: the 170 ms smoothing adds about 20 ms, not 170, because the reference is
predicted forward and the ramp lagged too.

Tested offline afterwards (simulator and a replay of this run), as other ways to remove the humps with less lag:
feeding the smoothed speed forward (lead above 1) was no better than a shorter response at the same delay, with
more overshoot; limiting the ramp's acceleration (150-1000 deg/s^2, with or without braking ahead, or a jerk
limit) either let the humps through or overshot held balls by 13-60 deg in closed loop, because a limit cannot
tell estimate noise from a real stop.
