# The Toad

A smart camera gimbal that helps keep a chosen subject in frame. The first hardware goal is a camera that turns left and right to follow a face.

**Available now:** a local video demo that shows the original recording beside face, person or ball detections, and a live single-axis pan gimbal that follows a hand-held basketball from the GH5 II camera, on the Jetson Nano or on a laptop ([live gimbal tracking](#live-gimbal-tracking-camera-to-motor)).

**New to the project?** Start with the [visual system guide](docs/visual-guide.md): rendered architecture, frame flow, model alternatives, target states, motion, browser synchronization and experiment evidence. For the measured 12/60 mm photo calibration and its video integration limits, read [distortion and calibration integration](docs/calibration-integration.md).

For the original Jetson Nano 2GB, use the separate [TensorRT deployment and measured limitations](docs/jetson-nano.md). Its Python 3.6 runtime is separate from the desktop installation below.
For the current desktop-matching model, original footage and web interface, see [Nano desktop parity](docs/jetson-desktop-parity.md).

```text
Your video -> Find targets -> Track and select -> Compare the two views
```

## Run the demo

You need Python 3.11-3.13 and a browser. Start in this repository's folder. A GPU is optional.

**Windows PowerShell**

```powershell
py -3.13 -m venv .venv
.\.venv\Scripts\Activate.ps1
```

**macOS / Linux**

```bash
python3 -m venv .venv
source .venv/bin/activate
```

**Then, on any system:**

```bash
python -m pip install -e .
python scripts/download_models.py yunet
python -m toad_vision.viewer --video "your_video.mp4" --port 8766
```

Replace `your_video.mp4` with your video path. Open **http://127.0.0.1:8766**, then press **Play**. Stop the program with **Ctrl+C** in the terminal.

This installs the face demo. For people, balls or additional face models, see [model setup](docs/models-and-tools.md). For installation problems, see [platform setup](docs/cross-platform.md).

## Read the picture

- **Left:** original frame. **Right:** the same frame with detection boxes.
- **Yellow box:** something the model found. **Green box:** your selected target.
- **Blue dashed marker:** a predicted ball position during a short detection gap, not a detection.
- **Run model:** choose a model and device, then click **Load**. Pause and click a target on the right to select it.
- **Saved run:** replay an earlier experiment. Only the analyzed part is available.
- **Hover** a value or status to see what it means and what it does not measure.

You can pause, step one frame at a time, drag the timeline and change playback speed.

The motion panel shows the selected target's estimated speed and direction in **pixels per video second**. Ball predictions last at most 0.5 s. Camera movement and zoom affect these readings; actual metres/second are unavailable. See [motion and occlusion](docs/motion-and-occlusion.md).

Both sports-ball configurations now use **single-ball mode at confidence ≥0.50**: each qualified observation belongs to logical target **B1**, even if the backend changes its T ID. Multiple eligible boxes resolve to the highest confidence. The inspector shows both IDs, for example **B1 · T43**. Missing or lower-score observations still leave the target unavailable; a later qualified detection automatically resumes B1. See [single-ball tracking](docs/single-ball-tracking.md).

The **Angular velocity** panel and right-hand overlay show signed camera-relative yaw rate in **deg/s** and **rad/s**. All 19 existing compatible recordings automatically select photo-derived geometry by source hash and their file-level focal snapshot: 12/60 mm use the measured endpoints, while interior settings such as **27 mm** use an explicitly unvalidated endpoint interpolation. Outputs stay **Approximate**, with actual 8/5 endpoint provenance and zero directly measured views at interior settings. These estimates assume constant focal length and a centered crop; they do not compensate zoom or establish video accuracy. Strict video-calibration upload remains available. Three actual observations are required for velocity; missing targets clear rates. See [photo-estimate operation](docs/photo-calibration-estimates.md) and [formulas](docs/angular-velocity.md).

## Live gimbal tracking (camera to motor)

The live chain turns the pan axis so that a hand-held basketball stays in frame. Colours mark the status of each part:
**green** runs by default in the start scripts, **yellow** is opt-in through a `TOAD_*` variable and has been tested live on the rig, **grey** is implemented but not recommended, and **dashed red** is planned only.

```mermaid
flowchart TD
    accTitle: Live Pan Gimbal Chain
    accDescr: The GH5 II feeds a capture card. The Nano or a laptop detects the ball, the host planner turns it into a base-frame angle, filters it with a Kalman filter and sends ramp set points over serial to the STM32H7, whose position and velocity loops drive the pan motor. The measured motor angle feeds back into the target angle.

    subgraph S1["1 Camera and capture"]
        cam["GH5 II, 12 mm, lens O.I.S. off<br/>HDMI to UGREEN 15389 capture card"]
        v4l["V4L2 MJPG read, 2 driver buffers<br/>frozen-frame check: 3 identical frames hold the pan"]
        cam --> v4l
    end

    subgraph S2["2 Detect and track"]
        nano["Nano: TensorRT YOLO26s<br/>640x384 engine, sequential"]
        fast["Nano fast path: 720p capture, driver timestamps,<br/>448x256 engine, GPU/CPU pipeline, ByteTrack"]
        lowlat["Standard since 2026-11-16 (run_live.sh tuned):<br/>GPU letterbox, tracking between detections,<br/>256x256 crop engine; ball position 7 ms after the frame read"]
        lap["Laptop: PyTorch YOLO26s + BoT-SORT"]
        trk["Single-ball rule: highest confidence<br/>at or above 0.50 becomes target B1"]
        nano --> trk
        fast --> lowlat --> trk
        lap --> trk
    end
    v4l --> nano
    v4l --> fast
    v4l --> lap

    subgraph S3["3 Pan planner on the host, gimbal_bridge.py"]
        geo["Undistort the ball centre to a bearing<br/>times the measured bearing scale"]
        z["Base-frame target angle z =<br/>motor angle at exposure time + bearing"]
        kf["Constant-velocity Kalman filter on z<br/>innovation gate, decaying rate prediction"]
        cut["Deceleration cut: a frame behind the<br/>prediction by more than 3 sigma keeps 30% of the rate"]
        corr["Correction: gain times the remaining error"]
        dead["Soft deadband 1.5 deg; correction gain 0.45<br/>in run_live.sh tuned (2026-11-16 sweeps)"]
        ramp["Ramp set point: catch up over one frame,<br/>then follow the Kalman rate, hold after 250 ms"]
        geo --> z --> kf --> corr --> ramp
        cut -.-> kf
        dead -.-> corr
    end
    trk --> geo

    subgraph S4["4 Serial link, gimbal_link.py"]
        send["TARGET angle + rate, re-sent every 40 ms<br/>ESTOP on every exit path"]
        poll["POS poll 30-50 Hz,<br/>timestamped motor angle"]
    end
    ramp --> send

    subgraph S5["5 STM32H7 firmware, SimpleFOC"]
        ext["Extrapolate each TARGET with its rate for at most 100 ms<br/>PING watchdog disables the axis"]
        pos["Position loop P = 20<br/>+ velocity feed-forward"]
        vel["Velocity PI 1.0 / 1 to voltage<br/>FOC with SVPWM"]
        mot["Pan motor + AS5600 encoder"]
        ext --> pos --> vel --> mot
    end
    send --> ext
    mot --> poll --> z

    planA["Planned: pause the predicted rate<br/>for about 0.3 s after a sudden stop"] -.-> kf
    usbcam["Planned: low-latency camera directly<br/>on the Nano, no HDMI capture"] -.-> v4l
    notrec["Implemented, not recommended:<br/>still window, feed-forward deadband"] -.-> corr

    classDef live fill:#d9f2d0,stroke:#2e7d32,color:#111
    classDef optin fill:#fff1bf,stroke:#b8860b,color:#111
    classDef grey fill:#e6e6e6,stroke:#777,color:#111,stroke-dasharray: 4 3
    classDef planned fill:#ffffff,stroke:#c62828,color:#111,stroke-dasharray: 6 4
    class cam,v4l,nano,lap,trk,geo,z,kf,corr,ramp,send,poll,ext,pos,vel,mot live
    class fast,lowlat,cut,dead optin
    class notrec grey
    class planA,usbcam planned
```

**Why the loop is built this way.** The camera turns with the motor, so the planner adds the motor angle at the moment of exposure to the ball's bearing. That gives an angle `z` in the fixed base frame, which does not move when the camera turns. The capture lead (time from exposure to frame arrival) and the bearing scale were both measured: a static ball, the pan turned by hand in `observe` mode, and a regression of bearing against motor angle. The Kalman filter estimates the ball's angular rate from `z`. The ramp set point gives the board a continuous trajectory instead of one jump per frame. The firmware extrapolates that trajectory between commands.

| Part | Status | Switch | Measured on this rig |
| --- | --- | --- | --- |
| Two V4L2 capture buffers | Default | `TOAD_CAPTURE_BUFFERS` | 1080p screen-to-arrival median 169.9 ms with 2 buffers, 234.6 ms with the driver's 4 |
| Frozen-frame hold | Default | always on | Added after a frozen capture card drove the pan to its 85 deg limit |
| TensorRT YOLO26s 640x384 on the Nano | Opt-in (default before 2026-11-14) | `TOAD_ENGINE_SIZE=640x384` | 9.75 results/s sequential, 12.8 pipelined |
| 720p + 448x256 engine + GPU/CPU pipeline | Default since 2026-11-14, live-tested | `TOAD_CAPTURE_SIZE`, `TOAD_ENGINE_SIZE`, `TOAD_PIPELINE` | 15.1 results/s sequential, 24.4 pipelined (about 23.4 in live runs); 95% detection, median score 0.94 |
| ByteTrack on the Nano | Default since 2026-11-14, live-tested | `TOAD_TRACKER` | Same 94% detection as BoT-SORT; tracking time 13.7 ms to about 1-5 ms |
| YOLO26n for the basketball | Rejected | `TOAD_MODEL` | Median ball score 0.09 |
| GPU letterbox (`gpu_preprocess.py`) | Default in `start_gh5_live.sh` and `run_live.sh tuned` (since 2026-11-16) | `TOAD_GPU_PREPROCESS` | Same pixels as the CPU path within one grey level (ball score within 0.004); 720p letterbox + inference 36.5 ms vs 50.3 ms. See [tracking between detections](docs/nano-tracking-between-detections.md) |
| Tracking between detections (`ball_tracker.py`) | Default in `run_live.sh tuned` since 2026-11-16, live-tested | `TOAD_TRACK_BETWEEN=1` | Rig 2026-11-14: rows 26 to 50/s, frame read to ball position 61 to 6 ms median; still-ball pan with the motor RMS 0.56 to 0.24 deg, reversals 2.2 to 0.6/s. Hand-moved ball 2026-11-16 (motor off): frame read to ball position 79 to 7 ms median, tracker within 2.7 px (p90) of each detection, never lost. See [the 2026-11-16 results](docs/gain-sweep-2026-11-16.md) |
| Crop detector around the tracked ball | Default in `run_live.sh tuned` since 2026-11-16 | `TOAD_CROP_ENGINE_SIZE=256x256` | 256x256 engine on a crop of 2.5x the ball: found 100% on the rig clip, 23 ms vs 36.5 ms per detection; detections 18.8 to 25.3/s with tracking (26.2/s live on 2026-11-16) |
| Capture lead and bearing scale | Default, per capture size | `TOAD_PAN_CAPTURE_LEAD_MS`, `TOAD_PAN_BEARING_SCALE` | Nano 720p 85 ms / 0.80 (driver time stamps), 1080p 130 ms / 0.84; laptop 80 ms / 0.81; residuals 0.52 / 0.36 deg |
| Driver capture timestamps | Default at 720p, live-tested | `TOAD_PAN_CAPTURE_TIME=driver\|host` | Nano 720p fast path 85 ms / 0.80, residual 0.47 deg |
| Base-frame Kalman filter, current-rate feed-forward | Default | `TOAD_PAN_RATE_MODE=kalman`, `TOAD_PAN_KALMAN_FEED_FORWARD=current` | Replaced camera-relative rates, which swung the pan +-80 deg |
| Ramp set point with 40 ms re-send | Default | `TOAD_PAN_SETPOINT_MODE=ramp` | Still-ball wobble 0.77 to 0.28 deg RMS, no set-point jumps between frames |
| Smooth set-point generator | `run_live.sh smooth`, not yet run on the rig | `TOAD_PAN_SETPOINT_MODE=smooth`, `TOAD_PAN_SMOOTH_RESPONSE_MS` (200), sweep with `TOAD_PAN_SMOOTH_RESPONSE_SCHEDULE` | Replays of four Nano runs: commanded moves with one velocity hump 15-30% to 88-96% (the ball's own: 92-100%), commanded acceleration p99 1200-2500 to 280-350 deg/s^2; simulator: 100%, no reversals at holds; 1-3 deg more rms off-centre. See [the smooth set point](docs/smooth-setpoint-2026-11-16.md) |
| Correction gain 0.45 | Default in `run_live.sh tuned` since 2026-11-16 (`start_gh5_live.sh` alone: 0.5) | `TOAD_PAN_CORRECTION_GAIN`, sweep with `TOAD_PAN_GAIN_SCHEDULE` | Two live gain sweeps with low-latency vision: still ball steady at 0.35-0.65 (0.03 deg, no reversals); while moving, higher gains centre about 1 deg better but shake more (reversals 0.4/s at 0.45, 1.1-1.3/s at 0.55-0.65 in step-and-hold motion). Chosen for the least shaking; gain 0.7 rang at 3.7 Hz with the old vision, 1.0 at about 3 Hz. See [the 2026-11-16 results](docs/gain-sweep-2026-11-16.md) |
| Soft deadband 1.5 deg | Default in `run_live.sh tuned` | `TOAD_PAN_CORRECTION_DEADBAND_DEG=1.5` | Fast path still-ball reversals 8.4 to 4.8 per second (at gain 0.7). With low-latency vision the pan settles about 1 deg short at holds; a smaller zone is untested |
| Deceleration cut | Opt-in, live-tested | `TOAD_PAN_KALMAN_STOP_SIGMA=3` | Replay of 19 stops: overshoot 0.73 to 0.39 deg, reversals 3.1 to 1.8 per stop; replaying one live run with and without it gave a smaller gain (2.9 to 2.2) |
| Firmware PID: velocity PI 1.0 / 1, position P 20 | Default | `TOAD_MOTOR_VEL_P`, `TOAD_MOTOR_VEL_I`, `TOAD_MOTOR_POS_P` | +-10 / +-5 deg steps in about 0.2 s with at most 0.4 deg overshoot; P 12 lagged more (40 vs 30 ms) without less shaking after stops |
| Damped motor PID: velocity P 1.3, I 0.3, position P 20 | Rejected | `TOAD_MOTOR_VEL_P`, `TOAD_MOTOR_VEL_I`, `TOAD_MOTOR_POS_P` | 2026-11-14: push overshoot unchanged (3.1 vs 3.0 deg), centring worse (median 1.37 vs 0.42 deg off). The pan is friction-dominated: camera-mounted steps stop 0.3-1.3 deg short and never overshoot at any gain. The ringing after pushes comes from the planner chasing frames taken while the camera snaps back |
| PID calibration with the camera mounted | Opt-in | `bash run_live.sh tuned --calibrate`, then `--saved-pid` | Steps of 6 and 12 deg at the live 3 rad/s and 3 V limits; picks velocity P, I and position P for the lowest settling time plus overshoot, ring, jitter and shortfall penalties. First hardware run (2026-11-14): no overshoot at any gain, stiffest set (velocity P 2.0, position P 26) stopped closest |
| Still window, feed-forward deadband | Implemented, not recommended | `TOAD_PAN_STILL_WINDOW_MS`, `TOAD_PAN_KALMAN_FF_DEADBAND_DEG_S` | Still window caused 1.9 deg (p90 6 deg) target jumps when it switched |
| Capture lead detected from the run | Default in the start scripts | `TOAD_PAN_LEAD_DETECT=on\|report\|off`; `TOAD_PAN_CAPTURE_LEAD_MS` is the fallback | Replayed records: 720p runs switched after 20-22 s to 87-100 ms, 1080p runs to 133 and 161 ms; runs without a clear minimum keep the fallback |
| Withhold the rate after a filter restart, dead-zone gain, hold on loss | Opt-in, replay-tested only | `TOAD_PAN_KALMAN_MIN_UPDATES=5`, `TOAD_PAN_CORRECTION_DEADBAND_GAIN=0.05`, `TOAD_PAN_RAMP_HOLD_ON_LOSS=1` | Still-ball push test: set point more than 1 deg off the ball 65% to 10% of the time; moving-ball replays within 1% |
| Selection threshold | Default 0.50 | `TOAD_THRESHOLD` | 2026-11-14 still-ball run scored the ball at a median 0.40 (earlier runs 0.93); 0.35 would double the usable frames |

### Before every live run

- The GH5 II is on and awake, has enough battery, and has the lens O.I.S. switch set to **OFF**. The ball is in view.
- Only one computer uses the capture card and the ST-LINK at a time. Plug both into the computer that runs the tracker.
- After a program closes the capture card, wait about 10-15 s before the next run; the card freezes briefly. A laptop also shows a still picture for about 12 s after opening it, and the frozen-frame check holds the pan meanwhile.
- `TOAD_PAN_SIGN=1` is the measured sign for this rig. On a new rig, measure it first with `TOAD_GIMBAL=observe` (reads the pan angle with the axis disabled).
- To check detection without moving the motor, replace `TOAD_GIMBAL=serial TOAD_PAN_SIGN=1 TOAD_MOTOR_ALLOW_WEAK=1` with `TOAD_GIMBAL=off` in the commands below.

### Run it on the Jetson Nano

**Standard configuration (since 2026-11-16):** `run_live.sh tuned`, which is low-latency vision (GPU letterbox, tracking between detections, 256x256 crop engine) and correction gain 0.45, chosen for the least shaking and fewest motor reversals. From the laptop, `bash scripts/nano_live.sh` runs it and copies the results to `~/Downloads/gh5_runs/`. Measurements and the alternatives (gain 0.35 for even less shaking in fast swings, 0.55-0.65 for tighter centring): [docs/gain-sweep-2026-11-16.md](docs/gain-sweep-2026-11-16.md).

**Smooth set point (2026-11-16, not yet run on the rig):** `run_live.sh smooth` (`bash scripts/nano_live.sh smooth`) is `tuned` with the per-frame ramp replaced by a set-point generator that frames only steer: one velocity hump per correction instead of several, commanded acceleration about a fifth of `tuned`, for 1-3 deg more rms off-centre. It took the commanded moves with a single velocity hump from 15-30% to 88-96% on replays of four recorded runs (the ball's own velocity: 92-100%) and to 100% in a closed-loop simulator. Design, results and the rig checks: [docs/smooth-setpoint-2026-11-16.md](docs/smooth-setpoint-2026-11-16.md). `python3 deploy/jetson_nano/pan_sim.py sim` runs the simulator, `... replay <record>` replays a run.

For six-side accelerometer calibration on the MPU-compatible IMU, see [the calibration guide](docs/imu-calibration.md).

1. **Copy changed code to the Nano** (only after editing files on the laptop). From this repository on the laptop:

   ```bash
   bash scripts/sync_nano.sh
   ```

   It compares the runtime files, backs up and replaces the changed ones in `~/toad_desktop` on the Nano, then checks them with the Nano's Python 3.6.

2. **Connect from the laptop** and forward the Nano's preview page to the laptop's port 8879:

   ```bash
   ssh -F ~/.ssh/toad_nano_config -L 8879:127.0.0.1:8878 toad-nano
   ```

   If `192.168.120.32` does not answer on the direct cable, use the Nano's IPv6 link-local address (`%%` is a literal `%` for ssh):

   ```bash
   ssh -F ~/.ssh/toad_nano_config -o HostName='fe80::9cad:f84b:6098:305e%%enp0s31f6' \
       -o HostKeyAlias=192.168.120.32 -L 8879:127.0.0.1:8878 toad-nano
   ```

   Port 8879 keeps the laptop's own port 8878 free for `start_desktop_live.sh`. Forwarding to 8878 makes a later laptop run fail with `Address already in use`.

3. **Start tracking on the Nano.** The short way is one preset name:

   ```bash
   cd ~/toad_desktop
   bash run_live.sh tuned          # or: smooth, tuned-nov14, fast, 1080p, observe, detect; add --print to see the settings
   ```

   `tuned` is the standard since 2026-11-16: the fast path below with low-latency vision (GPU letterbox, tracking between detections, 256x256 crop engine), correction gain 0.45 and the 2026-11-14 planner fixes; the measurements behind it are in [the 2026-11-16 results](docs/gain-sweep-2026-11-16.md). `smooth` is `tuned` with the smooth set-point generator ([docs/smooth-setpoint-2026-11-16.md](docs/smooth-setpoint-2026-11-16.md)); sweep its response with `TOAD_PAN_SMOOTH_RESPONSE_SCHEDULE=250,200,160,130`. `tuned-nov14` is the previous standard (plain fast-path vision, gain 0.7). `fast` is the fast path alone, for A/B comparisons. Add `--calibrate` to tune the motor PID with the camera mounted before the run: the pan steps by up to 12 deg for about a minute (keep hands and cables clear), the result is saved to `calibrations/pid_axis1.json`, and the run uses it. `--saved-pid` reuses the last calibration without moving. `python3 pid_calibrate.py --simulate` shows the search on a simulated pan. A variable you set yourself overrides the preset, for example `TOAD_PAN_CORRECTION_GAIN=0.55 bash run_live.sh tuned`. `bash run_live.sh tuned --print` prints the full equivalent command. Before 2026-11-16 the fastest tested configuration was:

   ```bash
   cd ~/toad_desktop
   TOAD_GIMBAL=serial TOAD_PAN_SIGN=1 TOAD_MOTOR_ALLOW_WEAK=1 TOAD_MODEL=yolo26s TOAD_TRACKER=bytetrack \
   TOAD_CAPTURE_SIZE=1280x720 TOAD_ENGINE_SIZE=448x256 TOAD_PIPELINE=1 \
   TOAD_PAN_CAPTURE_TIME=driver TOAD_PAN_CAPTURE_LEAD_MS=85 TOAD_PAN_BEARING_SCALE=0.80 TOAD_MOTOR_POLL_HZ=50 \
   TOAD_PAN_CORRECTION_GAIN=0.7 TOAD_PAN_CORRECTION_DEADBAND_DEG=1.5 TOAD_PAN_KALMAN_STOP_SIGMA=3 \
   bash start_gh5_live.sh auto
   ```

   Since 2026-11-14 the script's defaults are this fast path (720p, 448x256 engine, pipelined, ByteTrack, driver time stamps, lead 85 ms, bearing scale 0.80, motor poll 50 Hz) with the GPU letterbox on; the planner defaults stay gain 0.5 without the dead zone or deceleration cut. `TOAD_CAPTURE_SIZE=1920x1080 TOAD_ENGINE_SIZE=640x384 TOAD_PIPELINE=0 TOAD_TRACKER=botsort` restores the 1080p chain (its lead 130 ms, host time stamps and scale 0.84 follow from the capture size).

4. **Watch and stop.**
   - Open http://127.0.0.1:8879 in the laptop's browser.
   - Press **Ctrl+C** in the SSH terminal to stop. The program sends ESTOP on exit, and the firmware also disables the axis if the link stops sending PING for 1 s.
   - Records are saved on the Nano as `~/toad_desktop/results/gh5-live-<time>.jsonl` plus `.motor.jsonl` (motor poll) and `.commands.jsonl` (every TARGET line with its hand-over, write and OK times). The Nano clock resets on boot, so the time in the file name can be wrong.
   - `bash scripts/fetch_nano_runs.sh` copies them to the laptop, figures to `~/Downloads/gh5_runs/pngs/` named by when the run started in Eastern time (`YYMMDD_HHMM.png`, e.g. `261116_1718.png`; `pngs/.names.tsv` maps each to its run) and records, motor logs and reports to `~/Downloads/gh5_runs/records/`, and prints the newest run. `bash scripts/nano_live.sh` does steps 2-4 in one go with the standard `tuned` preset (or give another preset): it starts the run over SSH with the preview forwarded to 8879, and after **Ctrl+C** copies that run's files there.

### Run it on a laptop

The laptop runs PyTorch YOLO26s on its own GPU. Plug the capture card and the ST-LINK into the laptop, then run from this repository:

```bash
TOAD_GIMBAL=serial TOAD_PAN_SIGN=1 TOAD_MOTOR_ALLOW_WEAK=1 bash scripts/start_desktop_live.sh auto
```

- The defaults are the laptop-measured values: capture lead 80 ms, bearing scale 0.81, Kalman + ramp, gain 0.5.
- Add `TOAD_PAN_KALMAN_STOP_SIGMA=3` to try the deceleration cut, which has been tested live only on the Nano.
- Open http://127.0.0.1:8878 to watch, and press **Ctrl+C** to stop.
- Records go to `results/desktop-live/`.
- Close any SSH session that forwards port 8878 first.

### Read a run: status line and tracking report

While a run is going, one status line per second (`TOAD_STATUS_S`) shows the ball's confidence and how often it was found, how far it is off centre, the ball, set point and motor angles, the error between them, the capture lead in use, events such as filter restarts and stop cuts, and the frame rate:

```text
[  12.0s] ball found 96% conf 0.62 | off-centre +1.4deg (rms 0.8deg) | ball at -3.0deg moving +0.0deg/s | set -2.6deg motor -2.7deg error -0.3deg | lead 98ms detected | 23.4 frames/s, age 41ms
[  13.0s] ball LOST (best 0.31 < 0.50, no_selected_observation) | motor -2.7deg | lead 98ms detected | 23.1 frames/s, age 40ms
```

`TOAD_GIMBAL_PRINT=1` adds the same information for every frame, with the command sent.

When the run ends, including after **Ctrl+C**, a tracking report is printed and saved as `<records>.metrics.json`. Its headline is **on target**: the share of the run in which the ball was found and within 2 deg of centre. Below it are the detection rate and losses, the off-centre error (median, rms, p90) for a still and a moving ball, how far a moving ball is trailed (in degrees and milliseconds), recentring times after the ball was more than 3 deg off, motor reversals with a still ball, and the capture lead the run points to. To compare runs while tuning, give several records; the table shows one row per run and the settings that differ:

```bash
python3 pan_metrics.py results/gh5-live-*.jsonl          # on the Nano, in ~/toad_desktop
.venv/bin/python deploy/jetson_nano/pan_metrics.py results/desktop-live/gh5-live-*.jsonl   # laptop
```

The report ends with the **latency of every stage**, from the ball in front of the camera to the motor following it (median / p90 in ms): camera (exposure to the V4L2 time stamp: the capture lead, detected from the run when its camera motion makes it clear, else the configured value), driver queue, MJPEG decode, wait for the vision loop, vision (frame to ball position), planner, serial (sender wait, write and the board's OK, from `.commands.jsonl`), and motor (the delay that best aligns the POS samples with the set point the board was given; it needs the set point to move by at least 2 deg). It gives exposure to the board's OK per frame and the total to the motor; with a still ball the total stops at the board (`>N` in the comparison's `e2e` column). `pipeline_latency.py` prints the same stages for one run, or one row per run plus all runs together:

```bash
python3 pipeline_latency.py results/gh5-live-*.jsonl     # on the Nano, in ~/toad_desktop
python3 deploy/jetson_nano/pipeline_latency.py ~/Downloads/gh5_runs/records/gh5-live-*.jsonl   # laptop
```

Records made before 2026-11-16 have no `.commands.jsonl`: the serial stage then comes from the next rows' link snapshots or, where a ramp refresh overtook the line, from the run's median write-to-OK time (marked as estimated).

Every run with a motor log also saves `<records>.accel.png` (and its numbers in `<records>.accel.json`): the commanded and actual pan acceleration over the whole run, with angle, velocity and acceleration zoomed into the three 4-s windows with the most commanded acceleration. The commanded curve is the set point the board was given (every acknowledged TARGET line in `<records>.commands.jsonl`, extrapolated as the board does; older records: the logged ramps); the actual one is the STM32 rate from the 50 Hz poll. The second title line counts the moves with one velocity hump, which the tracking report also prints. Both are differentiated with the same 100 ms least-squares slope, and the title gives the lag at which the motor best matches the command. `TOAD_PAN_FIGURE=off` skips it. To redraw a run with other settings:

```bash
python3 pan_figure.py results/gh5-live-<time>.jsonl --window-ms 60 --from-s 40 --to-s 80 --zooms 2
```

**Measured limits.**
- On the Nano the pan still trails a fast hand. The motor is about 4-13 deg behind a ball moving at 30-55 deg/s, depending on the run.
- Sudden stops can still swing the pan by a few degrees, because the per-frame ball angle jumps after hard stops.
- The laptop run was smoother: 5.5 / 8.4 deg behind at the same speeds.
- The Nano supply logs about 70 `soctherm` over-current alarms per 80 s run.
- The capture card freezes for roughly 10-15 s after a program closes it.

Details, more measurements and command options are in the [Nano deployment notes](deploy/jetson_nano/README.md), with background in [real-time deployment](docs/nano-realtime.md) and [latency optimization](docs/nano-latency-optimization.md).

## How the pipelines run

These are the offline video viewer's pipelines. The live gimbal chain is described [above](#live-gimbal-tracking-camera-to-motor).

**Each session runs one selected detector/tracker pipeline.** The seven options are alternatives, not seven models running together. Steps connected by `->` execute in order. YuNet and YOLO do not currently detect faces, people and balls in parallel.

Fresh processing in the viewer follows this flow for every frame:

```mermaid
flowchart TD
    accTitle: Fresh Viewer Per Frame Processing
    accDescr: One decoded image supplies the original display and one selected detector/tracker pipeline. Source-pixel observations feed selection and motion before the synchronized pair is shown.
    A["Video file"] --> B["Decode one frame + source-video timestamp"]
    B --> C["Original view: scale for display"]
    B --> D["Resize a copy for inference"]
    D --> E["Run ONE pipeline from the table below"]
    E --> F["Map boxes back to original-video pixels"]
    F --> G["Choose the observed target"]
    G --> H["Estimate image velocity / short ball-gap position"]
    H --> I["Draw boxes and motion on a copy of the decoded frame"]
    C --> J["Display the synchronized pair + frame information"]
    I --> J
```

The two views branch from the **same decoded frame**. This is a display branch, not parallel model inference. One worker processes frames and commands sequentially; the HTTP server and browser handle interaction separately.

<details>
<summary>All seven detector/tracker pipelines, step by step</summary>

The resize preserves aspect ratio. Widths below are the current configuration defaults. A **T ID** is a short track; a **P ID** is an experimental face-appearance association.

| Selected option | Steps inside this pipeline |
| --- | --- |
| **YuNet + IoU** | Resize to 640 px wide -> **YuNet** detects face boxes and landmarks -> filter/clip valid face boxes -> **IoU associator** matches overlapping boxes across frames -> face boxes with T IDs. |
| **MediaPipe + IoU** | Resize to 640 px wide -> convert BGR to RGB -> **MediaPipe FaceDetector**, in VIDEO mode, runs the short-range **BlazeFace** model with its internal 128 x 128 input -> filter/clip face boxes -> our **IoU associator** assigns T IDs. MediaPipe's video processing does not replace our explicit track-ID association. |
| **YuNet + SFace** | Resize to 960 px wide -> **YuNet** finds face boxes and landmarks -> **IoU associator** assigns T IDs -> crop/align each eligible face using its landmarks -> **SFace** extracts an appearance vector -> compare with the in-memory appearance gallery -> create a new P ID or reuse an unambiguous match. A small, clipped or unsuitable face can retain its box/T ID without a P ID. |
| **YOLO26n + ByteTrack** | Resize to 640 px wide -> **YOLO26n** detects objects, retaining COCO **person (class 0)** boxes -> **ByteTrack** predicts track motion and associates high-/low-confidence boxes -> person boxes with T IDs. There is no second face detector in this path. |
| **YOLO26s + BoT-SORT** | Resize to 640 px wide -> **YOLO26s** detects objects, retaining **person (class 0)** boxes -> **BoT-SORT** uses sparse optical flow for camera-motion compensation and associates boxes with track motion -> person boxes with T IDs. Appearance ReID is disabled. |
| **YOLO26n + ByteTrack / sports ball** | Resize to 960 px wide -> **YOLO26n** detects objects, retaining **sports ball (class 32)** boxes -> **ByteTrack** associates ball boxes -> ball boxes with T IDs. This reuses the person option's YOLO26n weights with different class, resolution and tracker settings. |
| **YOLO26s + BoT-SORT / sports ball** | Resize to 960 px wide -> **YOLO26s** detects objects, retaining **sports ball (class 32)** boxes -> **BoT-SORT** compensates for camera motion and associates ball boxes -> ball boxes with T IDs. This reuses YOLO26s weights; appearance ReID is disabled. |

YuNet and SFace run **in sequence**: SFace needs the faces and landmarks found by YuNet. IoU association, ByteTrack, BoT-SORT and the later Kalman motion estimator are tracking/math components, not extra pretrained detector downloads. BoT-SORT's camera-motion compensation adjusts track association; reported image velocity still includes camera movement and zoom.

Implementation: [detectors and trackers](src/toad_vision/backends.py), [appearance gallery](src/toad_vision/identity.py), and [configuration files](configs/).

</details>

<details>
<summary>What happens after tracking: selection, speed, prediction and outputs</summary>

Every selected detector/tracker feeds the same downstream components:

1. **Choose one target.** Face/person selection acquires a unique tracked candidate or uses your click, then follows that track; multiple candidates can be ambiguous. SFace can reacquire a matching appearance hypothesis. The two sports-ball configurations instead assume a single ball and assign the highest-confidence observation at or above 0.50 to B1, independently of T ID. Missing qualified observations produce no selected target.
2. **Estimate image motion.** Pass the selected center in original-video pixels and the source timestamp to **TargetMotion's constant-velocity Kalman filter**. After three actual observations, publish horizontal/vertical velocity, speed and direction. This adds no neural-network model and does not depend on playback speed.
3. **Handle a missing ball.** If the selected sports ball disappears after sufficient history, forecast its position for at most 500 ms while its predicted center stays inside the frame. Draw the blue advisory marker/spread. The selected target remains missing, yaw is withheld, and forecasts do not become new observations. Other target classes do not use this gap prediction. There is no full future-trajectory curve yet.
4. **Convert eligible motion into angular velocity.** With matching fixed-state calibration, transform the filter's same-time source position and two-dimensional velocity through the local undistortion derivative. Publish camera-relative yaw rate in radians/second and degrees/second. Warmup, missing targets, invalid geometry and unvalidated zoom leave rates empty.
5. **Prepare the result.** The viewer combines the original view, annotated view and matching frame information. New benchmark runs save both motion and angular telemetry in frame logs. Reloading, changing/clearing the target or seeking nonsequentially resets motion history. Every source/model Load clears the viewer's calibration binding; seeking within the loaded video retains it.

The related workflows have distinct jobs:

| Workflow | Actual sequence |
| --- | --- |
| **Offline benchmark** | Decode frame/timestamp -> resize -> selected detector/tracker -> select in inference-image coordinates -> restore source-pixel coordinates -> motion estimation -> optional calibrated yaw and yaw rate -> write frame/timing logs and optional annotated video -> aggregate measurements and provenance. GUI processing does not automatically save this benchmark. |
| **Saved-run replay** | Verify the recording against its saved hash, when present -> decode requested frame -> read that frame's saved detections, selection and motion -> draw the synchronized pair. No detector, tracker or motion estimator is rerun. Old logs without motion remain unavailable. |
| **Camera calibration** | Generate or inspect a chessboard -> measure its printed squares -> capture each fixed focal length/mode -> find corners -> fit K and distortion -> validate and preserve provenance. Measured 12/60 mm still-image fits now exist; matching video calibration remains unavailable. See [integration review](docs/calibration-integration.md). |
| **Optional angular calculation** | Benchmark calibration arguments or fresh viewer Calibration control -> validate fixed focal/capture geometry -> undistort the actually selected center for yaw -> map matching filtered position/velocity to camera-relative yaw rate. No motor control is connected. |
| **Controlled-gap evaluation** | Load a saved ball-detection log and verify its recording hash -> deliberately withhold one track's observations for a specified interval -> run the same motion estimator -> compare valid forecasts with withheld detector centers -> save errors, traces and paired previews. This tests artificial detector gaps, not independently labeled hidden-ball accuracy. |

Implementation: [viewer](src/toad_vision/viewer_engine.py), [target selection](src/toad_vision/selection.py), [motion](src/toad_vision/motion.py), [benchmark](src/toad_vision/benchmark.py), [calibration](src/toad_vision/calibration.py), [angular geometry](src/toad_vision/geometry.py), and [controlled-gap evaluation](scripts/evaluate_motion_gap.py).

</details>

## Which model should I use?

**Start with YuNet for faces, YOLO26n for people or balls.** Compare alternatives on your own footage.

A **detector** finds boxes in each image; a **tracker** connects them across frames. [YuNet](https://github.com/opencv/opencv_zoo/tree/main/models/face_detection_yunet) is the small face detector used by default. Our IoU tracker links boxes by how much they overlap. [SFace](https://github.com/opencv/opencv_zoo/tree/main/models/face_recognition_sface) adds face-appearance comparison to test whether a returning face matches an earlier one.

| Viewer option | Finds | Compute guidance | Strength | Main limitation |
| --- | --- | --- | --- | --- |
| [YuNet + IoU](configs/yunet.json) | Faces | Light CPU workload | Small download; simplest face setup | Small, turned or hidden faces can be missed; returning faces can get new IDs |
| [MediaPipe + IoU](configs/mediapipe.json) | Faces | Light CPU workload | Alternative using Google's short-range BlazeFace | Intended for close-up faces; extra dependencies; no Intel Mac wheel for the pinned release |
| [YuNet + SFace](configs/yunet_sface.json) | Faces and appearance matches | More CPU work per visible face | Experiments with matching a face after it disappears | Slower; can split or confuse identities; still experimental |
| [YOLO26n + ByteTrack](configs/yolo26n_bytetrack.json) | People | CPU or GPU; smaller YOLO | Lower-compute person baseline | Body boxes, not face boxes; no appearance matching or camera-motion compensation |
| [YOLO26s + BoT-SORT](configs/yolo26s_botsort.json) | People | CPU or GPU; more work than `n` | Larger detector; compensates for camera movement | More processing; appearance matching is disabled in our config |
| [YOLO26n + ByteTrack / sports ball](configs/yolo26n_ball_bytetrack.json) | Sports balls | Same `n` model at a larger input size | Starting point for basketball footage | Small, blurred or hidden balls are often lost; IDs can fragment |
| [YOLO26s + BoT-SORT / sports ball](configs/yolo26s_ball_botsort.json) | Sports balls | Same `s` model at a larger input size | Larger detector plus camera-motion compensation | Higher cost; continuous ball tracking is not established |

Compute labels are guidance, not verified minimum hardware. Person and ball options reuse YOLO weights with different settings. Sports-ball detection includes basketballs but does not distinguish sports.

**Tracking names:** IoU means box overlap. ByteTrack also uses lower-confidence detections to continue tracks. BoT-SORT adds camera-motion compensation; appearance matching is off here. See the [tracker guide](https://docs.ultralytics.com/modes/track/). Track numbers do not prove identity.

<details>
<summary>Compute details: CPU, GPU, memory, model size and image size</summary>

These are current project defaults. Download sizes are verified, rounded decimal MB from our [pinned model files](scripts/download_models.py), excluding Python and libraries.

| Model files | Download size | Frame width before inference | Devices supported here |
| --- | --- | --- | --- |
| YuNet | 0.23 MB | 640 px | CPU |
| BlazeFace short-range | 0.23 MB | 640 px; MediaPipe then prepares a 128 x 128 model input | CPU |
| YuNet + SFace | 38.93 MB combined | 960 px; SFace processes aligned face crops | CPU |
| YOLO26n | 5.54 MB | People: 640 px; balls: 960 px | CPU, NVIDIA CUDA, Apple MPS |
| YOLO26s | 20.42 MB | People: 640 px; balls: 960 px | CPU, NVIDIA CUDA, Apple MPS |

The [BlazeFace short-range model](https://developers.google.com/edge/mediapipe/solutions/vision/face_detector) is designed for close-up images; its internal input stays 128 x 128.

- **CPU work:** YOLO `n` means nano; `s` means small. The [official reference](https://docs.ultralytics.com/models/yolo26/#performance-metrics) lists 2.4 / 9.5 million parameters and 5.5 / 20.9 billion operations at 640. These are fused-detector figures, excluding tracking; checkpoint counts can differ. They are not application speed measurements.
- **GPU:** Optional for YOLO; select CPU, CUDA or available MPS in the GUI. Our face adapters use CPU only. Auto prefers CUDA, then MPS, then CPU. CUDA is tested; actual Mac/MPS execution is pending.
- **RAM / VRAM:** File size is not working memory. Libraries, decoded frames and intermediate results add memory use. Minimum RAM/VRAM per option is unverified. CPU mode needs no dedicated GPU memory; larger detectors and inputs generally need more working memory.
- **Image size / latency:** A 960 x 960 YOLO input has 2.25 times the pixels of 640 x 640; runtime need not scale equally. Larger inputs may help small targets at extra cost. SFace adds work per eligible face. Decoding, tracking and display also take time.

</details>

**Measured evidence:** The Linux [initial comparison](docs/measurements/2026-10-25-smoke/README.md) and [face/ball experiments](docs/measurements/2026-10-25-targets/README.md) record offline timings and limitations. Accuracy, reliable reentry, other-computer FPS and physical latency remain unverified. Installation: [model setup](docs/models-and-tools.md).

## What is in each folder?

```text
src/toad_vision/       The video, detection, tracking and calibration code
  viewer_assets/      The browser page and playback controls
configs/              Settings for each model and tracker
data/                 Video lists and recording settings
  raw/                Your local videos
  calibration/        Photos of the calibration board
models/               Downloaded model files
results/              Experiment logs, timings and annotated videos
scripts/              Download models, repeat experiments and check the viewer
tests/                Automated checks
docs/                 Explanations, setup help and experiment reports
  plans/              Implementation plans
  measurements/       Saved evidence from experiments
requirements/         Saved software setups
  platform/           Exact versions from specific test machines
.github/workflows/    Automatic tests for Windows, macOS and Linux
```

Videos, model weights and generated results are excluded from Git. The file-by-file explanation is in the [system walkthrough](docs/system-walkthrough.md).

## Current limits

Tracking can lose a target or assign a new number after it leaves the image. Recognizing a returning face is still experimental. Real 12/60 mm photo fits now support approximate runtime angles under explicitly assumed 4:3-to-16:9 geometry and fixed focal state. Their actual 8/5 view counts, unverified video mapping and lack of per-frame zoom telemetry still prevent a validated-video accuracy claim. Matching video calibration remains pending. The live pan works, but the rig-measured bearing scale (0.80-0.84) shows that the photo-to-video mapping is off by about 20%. Its limits are listed under [live gimbal tracking](#live-gimbal-tracking-camera-to-motor).

The demo has been tested on Linux. Windows and macOS testing is still pending. See [results and next steps](docs/progress-2026-10-25-portability-and-targets.md).

Standalone Nano USB capture and latest-frame scheduling: [real-time deployment](docs/nano-realtime.md).
GPU verification, measured CPU optimizations and remaining latency work: [Nano latency optimization](docs/nano-latency-optimization.md).
YOLO26n/s with ByteTrack/BoT-SORT and optical-flow trials: [Nano model/tracker comparison](docs/nano-model-tracker-flow.md).

## Gimbal motor control

The [gimbal driver](Stm32H7Driver/README.md) is firmware for a three-axis Teensy 4.1 gimbal (base, first joint, second joint) plus its Python control: `gimbal_pointing.open_pointing('COM5').aim(az, el)` points the camera with smoothing, inverse kinematics and safety guards. See the [Python API](Stm32H7Driver/PYTHON_API.md) for the controlling computer and the [runbook](Stm32H7Driver/RUNBOOK.md) for the rig. The Jetson tracking bridge (`deploy/jetson_nano/gimbal_bridge.py`) drives it through the same `stm32h7_driver` client.
