# Phase 2: vision-guided outer loop

```
 iPhone (Camo) --USB--> laptop (vision/)                         --serial 921600-->  ESP32 (src/track.cpp, 100 Hz)
                         path -> -bias -> motor map -> tracking limiter   T y t vy vt        tracking limiter (same math)
                         camera 30 fps -> bias (slow, gated)           <-- P telemetry 100 Hz  -> FF + PD -> PWM
```

The ESP32 only does what it is good at: drive both axes to the latest setpoint fast.
The laptop owns *where* the laser should be. Every launch runs a startup
calibration, so the vision side always knows how angles map onto the wall,
whatever pose the gimbal booted in.

## How Camo fits in

Camo has two halves: the **Camo Camera** app on the iPhone, and **Camo Studio** on the laptop.
Plug the phone in over USB (more reliable and lower latency than Wi-Fi) and open both. Camo
Studio then shows up as a normal webcam called "Camo" that any app can open: Zoom, OBS, or
`cv2.VideoCapture(index)`. That's all OpenCV sees.

You never touch the phone during a run. It sits on a tripod as a dumb camera. Clicking the
wall dots, jogging with WASD, and choosing paths all happen in the OpenCV window on the
**laptop**. Camera settings (resolution, frame rate, exposure) are set in Camo Studio on the laptop.

Free Camo is capped at 720p / 30 fps, and manual exposure/ISO is a Pro feature (Pro also unlocks
60 fps). 720p is plenty for spot tracking. On the free tier, dim the room lights instead of
lowering the exposure so the laser dot stands out. If you go Pro, 60 fps also roughly halves
the camera's share of the latency.

## Setup (once)

1. Flash the new firmware: `pio run -e track -t upload` (it is now the default env).
2. `pip install -r vision/requirements.txt`
3. Put **4 dark dots** on the wall in a rough rectangle (e.g. 1 m x 0.7 m) where
   the laser can reach: top-left, top-right, bottom-right, bottom-left.
4. Phone on a tripod / propped up, seeing all 4 dots. Open Camo on the phone and
   Camo Studio on the laptop. Make the laser dot the brightest red thing in frame (lower exposure
   in Camo Studio if you have Pro, otherwise dim the room lights). This matters more than anything else.
5. Find Camo's camera index: `python vision/main.py --list-cameras`

## Every run

```
cd vision
python main.py --port COM5 --camera 1                 # Windows
python main.py --port /dev/cu.usbserial-0001 --camera 1   # macOS
```

1. **Connect**: opening the port resets the ESP32, so the encoders zero at the current
   pose. Gains are pushed.
1b. **Motor test (~5 s, automatic)**: the gimbal goes to `HOME`, then runs each axis out and back
   open-loop at two PWM levels. From the measured speeds it fits friction PWM and PWM per
   deg/s for each motor and direction. That becomes the ESP32's feedforward, and the slew
   speed is capped at half the slower motor's top speed so nothing ever saturates. Results are
   cached in `motor_ff.json`. Set `CHARACTERIZE = False` to reuse them. **Make sure each axis can
   swing ~60° from HOME without hitting anything.**
2. **Wall dots**: the saved dots are shown. ENTER keeps them, `r` re-clicks them
   (TL, TR, BR, BL). Re-click if the phone moved.
3. **Jog**: the gimbal goes to `HOME` (yaw 0, tilt 50). Use `a/d` and `w/s`
   (1°), or capitals for 0.2°, to put the laser on the wall near the middle of the
   dots, then press ENTER.
4. **Auto-calibration** (~25 s, hands off): a 3x3 sweep around your pose, an affine fit,
   then a 4x4 grid across the dots, a quadratic fit, and a latency step test.
5. **Run**:

| key | action |
|---|---|
| `0`–`6` | center, square, circle, figure-8, triangle, star, lissajous |
| mouse click | laser goes to that point on the wall |
| `+` / `-` | faster / slower lap |
| `,` / `.` | smaller / bigger path |
| space | pause |
| `[` / `]` | latency −/+ 10 ms |
| `b` | reset vision correction |
| `m` | detector debug view (use it to tune exposure) |
| `l` | laser on/off |
| `c` | redo calibration |
| `q` | quit (returns to the boot pose so the next power-up zero matches) |

Overlay: green cross = desired, red circle = detected dot, blue dot = where the
model predicts the dot is based on the encoders. Each run logs a CSV to `vision/logs/`
for plots.

## How the outer loop works (and why)

Camo adds ~100–200 ms of lag. If you feed raw pixel error straight back, the loop chases
its own lag on a moving path and oscillates. Instead:

- **Feedforward**: `angles = map⁻¹(desired)` from the startup calibration puts the laser
  nearly on the target immediately.
- **Vision correction**: each frame, the detected dot is compared to where the map
  *predicts* it should be, using the encoder angles from when that frame was captured
  (`now − latency`). That residual is pure model error (fit error, backlash, a bumped
  tripod), not lag. It is low-passed into `bias`, and the command becomes `map⁻¹(desired − bias)`.

In simulation (boot offset, backlash, deadband, off-axis camera, 130 ms lag), knocking
the rig 1.5° after calibration pushed feedforward-only error to ~11% of the dot
span. With the vision correction it settled at ~3.7%.

## Control design (what changed from the original PD, and why)

The original `PDControl.cpp` was built for point-to-point moves. For tracking it has four problems:
1. **No velocity feedforward.** To hold a speed, the motor needs PWM ≈ friction + k·speed, and
   P-only control only produces PWM from position error. At kp 0.35, the ~80 PWM a 20°/s move needs
   means ~230 counts (~19°) of lag.
2. **D on raw velocity** (`-kd·v`) brakes intended motion. At kd 0.002 it was also effectively off
   (60°/s yaw = 1.4 PWM).
3. **The pwmMin floor** forced ≥38 PWM whenever not at target. That's the kick/buzz source, and if
   38 is under the real breakaway friction, the motor hums in place with steady-state error.
4. **No coupling**: each axis ran its own error, so yaw and tilt arrive at different times.

What `track.cpp` does now, every 10 ms:
- **Coupled tracking limiter.** One speed and acceleration limit on the (yaw, tilt) vector, so both
  axes move along one straight line and arrive together. The laptop sends goal *and* goal
  velocity, so on smooth paths the command carries that velocity with no lag. Limits only bite on
  jumps (path switch, click). Between packets the goal is extrapolated with its velocity, so the
  100 Hz command is continuous, not a staircase. The laptop runs the same limiter (`tracklimit.py`)
  at 90% of the limits, so the two never fight.
- **Feedforward + PD on tracking error.** `pwm = friction·blend + kv·vCmd + kp·err + kd·(vCmd − vMeas)`.
  Friction and kv come from the startup motor test. Friction fades in over the first 2°/s so it
  doesn't shove the motor past the goal at the end of a move.
- **Settle / park.** Only once the command has stopped:
  - Park when |err| ≤ tol, or when it crosses the target within exitTol (no hunting back).
  - While parked, restart only past exitTol.
  - If the motor is stuck while settling (encoder unchanged), the push ramps up 1.5 PWM per tick
    until it breaks away, then eases off. That removes the stiction hum and steady-state error.
  - While the command moves, it never parks, so there's no stop-start stutter.
- **Everything is telemetered at 100 Hz**: encoder, goal, slewed command, command velocity, PWM
  actually sent, settled, saturation. The laptop logs that (`logs/rx_*.csv`) and every setpoint it
  sent (`logs/tx_*.csv`), alongside the vision log (`logs/run_*.csv`).

The outer loop uses that feedback: the vision correction only learns while the ESP32 reports command
speed < 8°/s and no saturation (`BIAS_MAX_SPEED`). It has a soft deadband (`VISION_DEADBAND`) so pixel
jitter can't nudge a parked axis.

Simulator results (budget motor model: stiction above kinetic friction, asymmetric friction, back-EMF
limit, 50 ms motor lag, driver PWM ramp, 1-count encoder quantization, 0.35° backlash, 130 ms camera):

| | original-style PD (kp 0.8, no FF) | now |
|---|---|---|
| 20° step overshoot | 0.75° then **stuck humming** at 38 PWM | 0.16°, parks silently |
| final error | 0.9° | 0.18° (inside tol) |
| hold, PWM ticks ≠ 0 in 4 s | 379 (hum) | 0 |
| circle following error | — | 0.15° rms |
| path error, camera-measured (circle / fig-8 / lissajous) | 3.6% / 3.7% / 16.6% | 1.7% / 1.4% / 2.1% |
| rig bumped 1.5° after calibration (circle, ground truth) | 9.8% | 2.0% |

Sharp-cornered paths (square, star) get rounded at the acceleration limit. That's intentional:
it's the alternative to jerking.

## Tuning on the real rig

Watch the HUD's `inner:` line (PWM, following error, SATURATED).
- **Buzz while moving**: lower `kd` (velocity from 1-count encoder steps is noisy), then `SLEW_ACCEL`.
- **Twitch while parked**: raise `exit_tol`, then `VISION_DEADBAND`.
- **Overshoot at the end of moves**: lower `SLEW_ACCEL` or raise `kp`.
- **Lags behind on paths / following error grows with speed**: the motor test failed or is stale
  (check the startup printout), or lower `SLEW_VMAX`.
- **Parks short**: lower `tol`. The stiction boost handles breakaway, so you shouldn't need `pwm_min` changes.

- **Pointing floor = inner-loop `tol`**: yaw 3 / tilt 4 counts (~0.25° / 0.2°).
- **Laser not seen**: press `m`. The dot should be the only bright blob. Lower the exposure
  or adjust `LASER_MIN_SCORE`.
- **Calibration says too few points**: jog closer to the center of the dots, or
  shrink `COARSE_SPAN`.
- **Wobbles while tracking**: lower `BIAS_GAIN` or check the measured latency (`[`/`]`).
- Test without hardware: `python main.py --sim`, or headless:
  `python main.py --sim --headless --duration 30`.

## Serial protocol (src/track.cpp)

Laptop → ESP32, one per line:
`T yaw tilt [vyaw vtilt]` goal + goal velocity (100 Hz; the 500 ms watchdog parks if it stops) ·
`H` hold · `L 0|1` laser · `Z` zero · `G Y|P kp kd tol exitTol pwmMin pwmMax` ·
`R vmax accel` (deg/s, deg/s²) · `F Y|P f0+ kv+ f0− kv−` feedforward · `K` motor test ·
`W ms` watchdog · `?` ping. Plain `yaw tilt` works from the serial monitor (set it to **921600**).

ESP32 → laptop: `P yaw tilt goalY goalT cmdY cmdT vY vT pwmY pwmT settled sat` at 100 Hz,
`K Y|P f0+ kv+ f0− kv− vmax+ vmax− ok`, plus `READY`, `OK`, `ERR`, `WD`.
