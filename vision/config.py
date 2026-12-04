"""Tunable settings for the vision outer loop. Edit here or override on the command line."""

# ---------------------------------------------------------------- serial / ESP32
BAUD = 921600                # must match BAUD in src/track.cpp
SEND_HZ = 100                # setpoint stream rate. Commands are computed from the
                             # path on their own clock, not per camera frame, so this
                             # is a real 100 Hz feedforward even with a 30 fps camera.

# Inner-loop gains pushed to the ESP32: (kp, kd, tol, exit_tol, pwm_min, pwm_max)
#   kp  PWM per count of position error, on top of the feedforward
#   kd  PWM per count/s of velocity ERROR (command - measured)
#   tol / exit_tol  park when |err| <= tol; while parked, restart only past exit_tol
#   yaw 11.8 counts/deg, tilt 20.1 counts/deg -> 3 counts = 0.25 deg, 4 = 0.2 deg
# If an axis twitches while parked: raise exit_tol. If it parks short: lower tol or raise pwm_min.
# Tuned on the friction/stiction simulator (sim.py): overshoot 0.16 deg, no buzz on hold.
YAW_GAINS = (1.0, 0.08, 3, 6, 38, 180)
TILT_GAINS = (1.0, 0.10, 4, 8, 45, 180)

# Coupled slew limits (vector speed of (yaw, tilt) together), enforced on the ESP32.
# After the startup motor test, vmax is also capped at half of the slower motor's
# measured top speed, so the PID always has headroom (a saturated axis is what
# makes yaw and tilt drift out of sync).
SLEW_VMAX = 17.0             # deg/s
SLEW_ACCEL = 20.0            # deg/s^2. Gentle decel = the motor's own lag can't overshoot
OUTER_SLEW_FRACTION = 0.9    # laptop-side limiter runs at 90% of the inner limits, so the
                             # ESP32's limiter never has to clip what the laptop asked for

CHARACTERIZE = True          # run the motor test (K) at every startup. False = reuse motor_ff.json

YAW_LIMITS = (-180.0, 180.0)    # must match Pins.h
TILT_LIMITS = (0.0, 270.0)

# Pose the gimbal goes to before calibration (deg, relative to the boot pose).
# demo.cpp's square lived around yaw 0, tilt 50, so that is the default.
HOME = (0.0, 50.0)

# ---------------------------------------------------------------- camera (Camo)
CAMERA_INDEX = 1
# Windows camera driver API. Camo gives BLACK frames through DirectShow ("dshow") but works
# through Media Foundation ("msmf"). Options: msmf, dshow, any.
CAMERA_BACKEND = "msmf"
FRAME_W, FRAME_H = 1280, 720
CAMERA_LATENCY_S = 0.15         # starting guess; measured during calibration
CAPTURE_WAIT_S = 0.8
SERVO_WAIT_S = 0.5
# ---------------------------------------------------------------- laser detection
# Score = 0.6 * redness + 0.4 * brightness, where redness = R - (G+B)/2.
# Turn Camo's exposure DOWN so the dot is the brightest red thing in frame.
LASER_MIN_SCORE = 110           # peak score below this = "no laser seen" (raw frame, jog view only)
DIFF_MIN_SCORE = 35             # calibration: laser-on minus laser-off frame, peak must exceed this
LASER_MIN_CONTRAST = 35         # running: peak above the local background score near the prediction
TRACK_GATE_PX = 90              # running: only search this many pixels around the predicted dot
LASER_MAX_AREA_PX = 2500        # reject big red objects
ROI_MARGIN = 0.35               # during run, search the dot quad grown by this much

# ---------------------------------------------------------------- calibration
COARSE_SPAN = (4.0, 3.0)        # +/- yaw, tilt degrees around the start pose (3x3 grid)
FINE_GRID_N = 4                 # NxN grid over the dot area, from the coarse fit
FINE_MARGIN = 0.05              # extend the fine grid past the dots by this (wall units)
SETTLE_TIMEOUT_S = 6.0
SAMPLES_PER_POINT = 3           # frames averaged (median) for each laser-off / laser-on image
BL_PROBE_DEG = 6.0              # backlash probe: approach from this far on each side
BL_MAX_DEG = 12.0               # sanity cap on measured backlash
BL_TAKEUP_DPS = 12.0            # how fast the ESP32 crosses the slack on a reversal (deg/s).
                                # Higher = less stall at reversals, harder clunk when teeth meet
CAL_ROI_MARGIN = 0.5            # calibration: accept the dot only within the dots +50% of span
BORDER_PX = 10                  # ...and not within this many px of the image edge
CAL_WARN_RMS = 0.04             # fit worse than this: warn, but keep going (the camera corrects)
CAL_MAX_RMS = 0.25              # only worse than this (25% of dot span) is rejected
CAL_MIN_POINTS = 6
BL_DEFAULT = (5.0, 1.5)
BACKLASH_COMP = False           # False: no slack compensation (no extra jumps). Calibration
                                # instead approaches every point from the same side.
CAL_APPROACH_DEG = 6.0          # ...from this many degrees below on both axes (> the slack)         # used when the backlash probe gives a nonsense reading

# ---------------------------------------------------------------- outer loop
BIAS_GAIN = 0.12                # per-frame learning rate of the vision correction (moving paths)
EST_GAIN = 0.6                  # how fast the blue estimate snaps onto a seen red dot (per frame)
SERVO_STEP_GAIN = 0.8           # static target: each settled step removes 80% of the red-dot error
VISION_DEADBAND = 0.006         # wall units (0.6% of dot span, ~0.15 deg). Vision errors
                                # smaller than this are ignored, so detection jitter can't
                                # keep nudging the setpoint and waking parked motors. Soft
                                # deadband: errors above it are reduced by it, so there's no
                                # jump at the edge. Raise if parked motors twitch.
BIAS_GATE = 0.60                # ignore detections further than this from prediction (wall units)
BIAS_LIMIT = 1.00               # clamp on the correction (wall units)
BIAS_MAX_SPEED = 8.0            # deg/s. Only learn from vision when the ESP32's command
                                # velocity is below this and nothing is saturated: at speed,
                                # small latency errors look like position errors.
PATH_PERIOD_S = 30.0            # seconds per lap
PATH_SCALE = 0.38               # path half-size in wall units (dots span 0..1)
