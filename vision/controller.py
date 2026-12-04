"""Outer loop: feedforward through the calibrated motor map + vision-learned correction.

How the outer error reaches the motors:

    path(t) --(- bias)--> map_inverse --> VectorSlew (laptop, 100 Hz) --serial--> ESP32 goal
                                                                                  -> VectorSlew (ESP32)
                                                                                  -> FF + PD -> PWM
    camera frame --> dot position --compare--> map(encoder angles at frame time) --> bias (slow)

The camera never drives the motors directly. Camo lags ~150 ms, so the dot you see is where
the gimbal pointed that long ago. Raw pixel error fed back on a moving path makes the loop
chase its own lag. Instead the camera only corrects the *model* (bias), slowly, and only when
the ESP32 reports it is moving slowly and not saturated.
"""

import collections
import math

import numpy as np

import config
from camera import detect_laser_near
from tracklimit import track_step


class VectorSlew:
    """Laptop-side copy of the ESP32's coupled tracking limiter (tracklimit.py), at slightly
    lower limits so the ESP32's limiter never has to clip what we send. The goal's velocity
    is estimated by differencing the goal at the 100 Hz send rate (the path, the map and the
    bias are all smooth), and the limited velocity is sent to the ESP32 with each goal."""

    def __init__(self, start, vmax, accel):
        self.pos = [float(start[0]), float(start[1])]
        self.vel = [0.0, 0.0]
        self.vmax, self.accel = vmax, accel
        self._t = None
        self._goal_prev = None

    def step(self, goal, now):
        goal = [float(goal[0]), float(goal[1])]
        dt = 0.0 if self._t is None else min(now - self._t, 0.05)
        self._t = now
        if dt <= 0:
            self._goal_prev = goal
            return self.pos, self.vel
        gv = [0.0, 0.0]
        if self._goal_prev is not None:
            gv = [(goal[i] - self._goal_prev[i]) / dt for i in range(2)]
            s = math.hypot(*gv)
            if s > self.vmax:                       # a jump (path switch / click): limit it
                gv = [v * self.vmax / s for v in gv]
            if s < 1e-3:
                gv = [0.0, 0.0]
        self._goal_prev = goal
        self.pos, self.vel = track_step(self.pos, self.vel, goal, gv,
                                        self.vmax, self.accel, dt)
        return self.pos, self.vel


class OuterLoop:
    def __init__(self, motor_map, wall, latency):
        self.mm = motor_map
        self.wall = wall
        self.latency = latency
        self.bias = np.zeros(2)
        self.last_meas_uv = None
        self.last_meas_px = None
        self.last_pred_uv = None
        self.last_err = None
        self.err_hist = collections.deque(maxlen=90)   # ~3 s of tracking error
        self.rejects = 0
        self.learning = False
        self.last_seen_t = -1e9
        self._last_frame_t = 0.0
        self.settled_since = None
        self.est_offset = np.zeros(2)       # blue estimate correction (fast)
        self.frame_pred = None

    def reset_bias(self):
        self.bias[:] = 0.0

    def command(self, desired_uv):
        uv = np.asarray(desired_uv, dtype=float) - self.bias
        return self.mm.to_angles(uv)

    def _find_dot(self, frame, frame_t, gimbal):
        """Search for the red dot around the BLUE estimate at the moment this frame was taken
        (encoder angles then + offset), which already follows the gimbal's motion. Fall back
        to where the red dot was last seen, then to a wider search."""
        ang = gimbal.angles_at(frame_t - self.latency)
        self.frame_pred = None if ang is None else self.mm.to_wall(np.array(ang))
        tries = []
        if self.frame_pred is not None:
            est_px = self.wall.wall_to_px([self.frame_pred + self.est_offset])[0]
            tries.append((est_px, config.TRACK_GATE_PX))
        if self.last_meas_px is not None and frame_t - self.last_seen_t < 0.5:
            tries.append((self.last_meas_px, config.TRACK_GATE_PX))
        if self.frame_pred is not None:
            tries.append((est_px, 2 * config.TRACK_GATE_PX))
        for centre, radius in tries:
            px, _ = detect_laser_near(frame, centre, radius)
            if px is not None:
                return px
        return None

    def estimate_now(self, gimbal):
        """BLUE dot: best estimate of where the laser is RIGHT NOW (wall uv). Encoder angles
        (100 Hz, no camera lag) through the motor map, plus the offset that keeps it locked
        onto the red dot. Keeps working when the red dot is lost."""
        eff = gimbal.effective_now()
        if eff is None:
            return None
        return self.mm.to_wall(eff) + self.est_offset

    @property
    def red_lost_for(self):
        return max(0.0, self._last_frame_t - self.last_seen_t)

    def vision_update(self, frame, frame_t, gimbal, path, roi=None):
        """Call once per new camera frame. The red dot the camera sees is the truth."""
        self._last_frame_t = frame_t
        px = self._find_dot(frame, frame_t, gimbal)
        if px is None:
            self.last_meas_uv = None        # red lost: the blue estimate carries on from encoders
            self.learning = False
            return
        self.last_meas_px = px
        self.last_seen_t = frame_t
        meas = self.wall.px_to_wall(px)[0]
        self.last_meas_uv = meas
        if self.frame_pred is not None:     # snap the blue estimate onto the red dot (lag-aligned)
            self.est_offset += config.EST_GAIN * (meas - self.frame_pred - self.est_offset)
        st = gimbal.get_state()
        if st is None:
            return

        # ---- Static target (clicked point / center / paused): step-wise visual servo.
        # Wait until the gimbal has parked AND the camera lag has passed (so this frame shows
        # the result of the last move), then correct by most of the remaining red-dot error.
        if path.is_static:
            desired = path.current
            self.last_err = desired - meas
            self.err_hist.append(np.linalg.norm(self.last_err))
            if not st.settled:
                self.settled_since = None
                self.learning = False
                return
            if self.settled_since is None:
                self.settled_since = st.t
            self.learning = frame_t - self.settled_since > self.latency + config.SERVO_WAIT_S
            if not self.learning:
                return
            e = meas - desired                      # where the dot is minus where it should be
            mag = float(np.linalg.norm(e))
            if mag > config.VISION_DEADBAND:
                self.bias += config.SERVO_STEP_GAIN * e * ((mag - config.VISION_DEADBAND) / mag)
                self.bias = np.clip(self.bias, -config.BIAS_LIMIT, config.BIAS_LIMIT)
                self.settled_since = None           # wait for this correction to play out
            return

        # ---- Moving path: the dot is compared to where the gimbal pointed WHEN THE FRAME WAS
        # TAKEN (encoder history, now - latency), so camera lag isn't mistaken for error.
        self.settled_since = None
        self.last_err = path.point_ago(self.latency) - meas
        self.err_hist.append(np.linalg.norm(self.last_err))
        ang = gimbal.angles_at(frame_t - self.latency)
        if ang is None:
            return
        pred = self.mm.to_wall(np.array(ang))
        resid = meas - pred
        self.learning = st.sat == 0 and math.hypot(st.v_yaw, st.v_tilt) <= config.BIAS_MAX_SPEED
        if not self.learning:
            return
        d = resid - self.bias
        mag = float(np.linalg.norm(d))
        if mag > config.BIAS_GATE:
            self.rejects += 1
            if self.rejects < 15:
                return
        self.rejects = 0
        db = config.VISION_DEADBAND
        if mag > db:
            self.bias += config.BIAS_GAIN * d * ((mag - db) / mag)
            self.bias = np.clip(self.bias, -config.BIAS_LIMIT, config.BIAS_LIMIT)

    @property
    def rms_err(self):
        if not self.err_hist:
            return float("nan")
        e = np.array(self.err_hist)
        return float(np.sqrt((e ** 2).mean()))
