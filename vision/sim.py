"""Simulated rig for testing without hardware.

FakeSerial speaks the same line protocol as src/track.cpp (so GimbalLink is tested
for real), and SimCamera renders what an off-axis phone camera would see: a wall
with 4 dots and the red laser spot, delayed by a camera latency.

Deliberately nasty: unknown boot-pose offset, gearbox backlash, inner-loop deadband,
an off-axis camera (perspective), and a dull red distractor off the wall.
"""

import collections
import math
import random
import threading
import time

import cv2
import numpy as np

import config
from tracklimit import track_step

WALL_D = 2.5                      # m, gimbal to wall
DOTS_WORLD = np.array([[-0.5, 0.35], [0.5, 0.35], [0.5, -0.35], [-0.5, -0.35]])  # TL TR BR BL (y up)
TILT_LEVEL = 50.0                 # tilt angle (deg) at which the laser is level
WEAK_LASER = True                 # dim dot that loses to the window on raw brightness
SUNNY_WINDOW = True               # bright false target; the real room has one


class World:
    def __init__(self, yaw_offset=2.0, tilt_offset=-1.5, backlash_deg=(5.0, 1.0),
                 cam_latency=0.13):   # backlash per axis; the real rig's yaw has ~5 deg
        self.yaw_offset, self.tilt_offset = yaw_offset, tilt_offset
        self.backlash = backlash_deg
        self.cam_latency = cam_latency
        self.lock = threading.Lock()
        self.motor = np.zeros(2)      # encoder-side angles (what the ESP32 sees)
        self.out = np.zeros(2)        # output-side angles (where the laser points)
        self.out_hist = collections.deque(maxlen=400)
        self.laser_on = False
        self.dropout = 0.0            # test only: fraction of frames with the dot missing


class Motor:
    """Budget geared DC motor + TB6612: driver PWM ramp, stiction, Coulomb friction,
    speed proportional to (PWM - friction), first-order lag, quantized encoder."""

    def __init__(self, cpd, f_pos, f_neg, stiction, gain, tau=0.05):
        self.cpd = cpd
        self.f = (f_pos, f_neg)        # PWM lost to kinetic friction, per direction
        self.stiction = stiction       # PWM needed to break away from rest
        self.gain = gain               # deg/s per PWM above friction
        self.tau = tau
        self.v = 0.0                   # deg/s
        self.pwm_applied = 0           # after the driver's ramp (MotorDriver.cpp RAMP_STEP = 8)

    def set_pwm(self, pwm):
        d = pwm - self.pwm_applied
        self.pwm_applied += max(-8, min(8, d))

    def stop(self):
        self.pwm_applied = 0

    def step(self, dt):
        p = self.pwm_applied
        if abs(self.v) < 0.3 and abs(p) < self.stiction:
            self.v = 0.0
            return 0.0
        f = self.f[0] if p >= 0 else self.f[1]
        v_ss = math.copysign(max(abs(p) - f, 0.0) * self.gain, p) if p else 0.0
        self.v += (v_ss - self.v) * min(dt / self.tau, 1.0)
        if p == 0 and abs(self.v) < 0.5:
            self.v = 0.0
        return self.v * dt


class SimAxis:
    def __init__(self, cpd, lo, hi, kp, kd, tol, exit_tol, pwm_min, pwm_max):
        self.cpd, self.lo, self.hi = cpd, lo, hi
        self.kp, self.kd, self.tol, self.exit_tol = kp, kd, tol, exit_tol
        self.pwm_min, self.pwm_max = pwm_min, pwm_max
        self.f0 = [0.8 * pwm_min] * 2
        self.kv = [0.0, 0.0]
        self.prev = 0
        self.v_meas = 0.0
        self.parked = True
        self.pwm = 0
        self.sat = False
        self.boost = 0.0
        self.prev_err = 0.0


class FakeSerial:
    """Line-for-line Python port of src/track.cpp running against Motor models."""

    def __init__(self, world):
        self.w = world
        self.rx = collections.deque()
        self.rx_lock = threading.Lock()
        self.cmd_lock = threading.Lock()
        self.pending = collections.deque()
        cpd_y, cpd_t = 4250.0 / 360.0, 1809.0 * 4.0 / 360.0
        self.ax = [SimAxis(cpd_y, *config.YAW_LIMITS, 3.0, 0.25, 3, 6, 38, 180),
                   SimAxis(cpd_t, *config.TILT_LIMITS, 2.2, 0.25, 4, 8, 45, 180)]
        self.motors = [Motor(cpd_y, 32, 30, 40, 0.42), Motor(cpd_t, 40, 35, 47, 0.33)]
        self.goal = [0.0, 0.0]
        self.cmd = [0.0, 0.0]
        self.cmd_vel = [0.0, 0.0]
        self.goal_vel = [0.0, 0.0]
        self.goal_t = time.monotonic()
        self.play = [0.0, 0.0]; self.bl_off = [0.0, 0.0]; self.bl_vel = [0.0, 0.0]
        self.bl_side = [1, 1]; self.takeup = 40.0; self.bl_ext = [0.0, 0.0]
        self.vmax, self.acc = 20.0, 30.0
        self.have_target = False
        self.wd_ms = 500
        self.last_cmd = time.monotonic()
        self.running = True
        self._t_phys = time.monotonic()
        self._emit("READY track v3 sim")
        threading.Thread(target=self._run, daemon=True).start()

    # ---- host side (pyserial-like)
    def write(self, data):
        with self.cmd_lock:
            for line in data.decode().splitlines():
                self.pending.append(line.strip())

    def read(self, n):
        time.sleep(0.002)
        with self.rx_lock:
            out = b""
            while self.rx and len(out) < n:
                out += self.rx.popleft()
            return out

    def close(self):
        self.running = False

    def _emit(self, s):
        with self.rx_lock:
            self.rx.append((s + "\n").encode())

    # ---- physics
    def counts(self, i):
        return math.floor(self.w.motor[i] * self.ax[i].cpd)

    def pos_deg(self, i):
        return self.counts(i) / self.ax[i].cpd

    def _physics(self):
        now = time.monotonic()
        dt_total = min(now - self._t_phys, 0.05)
        self._t_phys = now
        n = max(1, int(dt_total / 0.001))
        with self.w.lock:
            for _ in range(n):
                for i in range(2):
                    self.w.motor[i] += self.motors[i].step(dt_total / n)
                    half = self.w.backlash[i] / 2
                    if self.w.motor[i] - self.w.out[i] > half:
                        self.w.out[i] = self.w.motor[i] - half
                    elif self.w.motor[i] - self.w.out[i] < -half:
                        self.w.out[i] = self.w.motor[i] + half
            self.w.out_hist.append((now, self.w.out.copy()))

    def _sleep_real(self, secs):
        t_end = time.monotonic() + secs
        while time.monotonic() < t_end:
            self._physics()
            time.sleep(0.002)

    # ---- firmware logic (mirrors track.cpp)
    def _anchor(self):
        for i in range(2):
            self.cmd[i] = self.pos_deg(i)
            self.cmd_vel[i] = 0.0
            self.ax[i].prev = self.counts(i)
            self.ax[i].v_meas = 0.0

    def _hold(self):
        self.have_target = False
        for i in range(2):
            self.ax[i].parked, self.ax[i].pwm = True, 0
            self.cmd_vel[i] = 0.0
            self.motors[i].stop()
        self.goal_vel = [0.0, 0.0]

    def _backlash(self, i, dt):            # mirrors backlashStep() in track.cpp
        c = self.cmd[i]
        if self.bl_side[i] > 0:
            if c > self.bl_ext[i]: self.bl_ext[i] = c
            elif c < self.bl_ext[i] - 0.15: self.bl_side[i], self.bl_ext[i] = -1, c
        else:
            if c < self.bl_ext[i]: self.bl_ext[i] = c
            elif c > self.bl_ext[i] + 0.15: self.bl_side[i], self.bl_ext[i] = 1, c
        target = 0.0 if self.bl_side[i] > 0 else -self.play[i]
        d = target - self.bl_off[i]; step = self.takeup * dt
        if abs(d) <= step:
            self.bl_off[i], self.bl_vel[i] = target, 0.0
        else:
            self.bl_off[i] += math.copysign(step, d); self.bl_vel[i] = math.copysign(self.takeup, d)

    def _slew(self, dt):
        age = min(time.monotonic() - self.goal_t, 0.05)
        g = [min(max(self.goal[i] + self.goal_vel[i] * age, self.ax[i].lo), self.ax[i].hi)
             for i in range(2)]
        self.cmd, self.cmd_vel = track_step(self.cmd, self.cmd_vel, g, self.goal_vel,
                                            self.vmax, self.acc, dt)

    BOOST_RATE = 1.5      # PWM per stuck tick while settling (mirrors track.cpp)
    BOOST_MAX = 60.0
    FRICTION_BLEND_DPS = 2.0

    def _control(self, i, dt):
        a, m = self.ax[i], self.motors[i]
        actual = self.counts(i)
        moved = actual != a.prev
        a.v_meas = 0.7 * a.v_meas + 0.3 * (actual - a.prev) / dt
        a.prev = actual
        v_tot = self.cmd_vel[i] + self.bl_vel[i]
        v_cmd = v_tot * a.cpd
        err = (self.cmd[i] + self.bl_off[i]) * a.cpd - actual
        moving = v_tot != 0.0
        crossed = (err > 0) != (a.prev_err > 0) and err != 0 and a.prev_err != 0
        a.prev_err = err

        def park():
            m.stop(); a.parked = True; a.pwm = 0; a.sat = False; a.boost = 0.0

        if not moving:
            if a.parked and abs(err) <= a.exit_tol:
                park(); return
            a.parked = False
            if abs(err) <= a.tol or (crossed and abs(err) <= a.exit_tol):
                park(); return
        else:
            a.parked = False
            a.boost = 0.0

        u = a.kp * err + a.kd * (v_cmd - a.v_meas)
        if moving:
            blend = min(abs(v_tot) / self.FRICTION_BLEND_DPS, 1.0)
            if v_cmd > 0:
                u += blend * a.f0[0] + a.kv[0] * v_cmd
            else:
                u -= blend * a.f0[1] + a.kv[1] * -v_cmd
        else:
            a.boost = (min(a.boost + self.BOOST_RATE, self.BOOST_MAX) if not moved
                       else max(a.boost - self.BOOST_RATE, 0.0))
            floor = a.pwm_min + a.boost
            if abs(u) < floor:
                u = math.copysign(floor, err)
        a.sat = abs(u) > a.pwm_max
        a.pwm = int(max(-a.pwm_max, min(a.pwm_max, round(u))))
        m.set_pwm(a.pwm)

    def _characterize(self, i, name):
        a, m = self.ax[i], self.motors[i]
        for mm in self.motors:
            mm.stop()
        self._sleep_real(0.2)
        start = self.counts(i)
        p1 = a.pwm_min + 8; p2 = a.pwm_min + 30
        v = [[0, 0], [0, 0]]
        for d, li in ((0, 0), (1, 0), (0, 1), (1, 1)):     # alternate, like track.cpp
            s = 1 if d == 0 else -1
            p = (p1, p2)[li]
            t0 = time.monotonic(); c0 = None
            while time.monotonic() - t0 < 0.3:
                m.set_pwm(s * p)
                if c0 is None and time.monotonic() - t0 >= 0.15:
                    c0 = self.counts(i); tm = time.monotonic()
                self._sleep_real(0.01)
            v[d][li] = (self.counts(i) - c0) / (time.monotonic() - tm)
            m.stop()
            self._sleep_real(0.25)
        res = []
        for d in range(2):
            va, vb = abs(v[d][0]), abs(v[d][1])
            kv = (p2 - p1) / (vb - va)
            f0 = min(max(p1 - kv * va, 0.0), p1)
            a.f0[d], a.kv[d] = f0, kv
            res += [f0, kv]
        vm = [(a.pwm_max - a.f0[d]) / a.kv[d] / a.cpd for d in range(2)]
        self._emit(f"K {name} {res[0]:.2f} {res[1]:.5f} {res[2]:.2f} {res[3]:.5f} "
                   f"{vm[0]:.1f} {vm[1]:.1f} 1 ok 0 0 0 0")

    def _handle(self, s):
        if not s:
            return
        c, args = s[0].upper(), s[1:].split()
        if c == "T" and len(args) in (2, 4):
            if not self.have_target:
                self._anchor()
            self.goal = [min(max(float(args[0]), self.ax[0].lo), self.ax[0].hi),
                         min(max(float(args[1]), self.ax[1].lo), self.ax[1].hi)]
            gv = [float(args[2]), float(args[3])] if len(args) == 4 else [0.0, 0.0]
            self.goal_vel = [max(-self.vmax, min(self.vmax, v)) for v in gv]
            self.goal_t = time.monotonic()
            self.have_target = True
            self.last_cmd = time.monotonic()
        elif c == "H":
            self._hold(); self._emit("OK H")
        elif c == "L":
            self.w.laser_on = args[0] == "1"; self._emit("OK L")
        elif c == "R" and len(args) == 2:
            self.vmax, self.acc = float(args[0]), float(args[1]); self._emit("OK R")
        elif c == "G" and len(args) == 7:
            a = self.ax[0 if args[0].upper() == "Y" else 1]
            a.kp, a.kd = float(args[1]), float(args[2])
            a.tol, a.exit_tol = int(args[3]), max(int(args[3]), int(args[4]))
            a.pwm_min, a.pwm_max = int(args[5]), int(args[6])
            self._emit("OK G")
        elif c == "F" and len(args) == 5:
            a = self.ax[0 if args[0].upper() == "Y" else 1]
            a.f0 = [float(args[1]), float(args[3])]; a.kv = [float(args[2]), float(args[4])]
            self._emit("OK F")
        elif c == "K":
            self._hold()
            self._characterize(0, "Y"); self._characterize(1, "P")
            self._anchor(); self._emit("OK K")
        elif c == "X" and len(args) == 3:
            self.play = [min(max(float(args[0]), 0), 15), min(max(float(args[1]), 0), 15)]
            self.takeup = max(float(args[2]), 1.0)
            self.bl_side = [1, 1]; self.bl_off = [0.0, 0.0]; self.bl_vel = [0.0, 0.0]
            self.bl_ext = list(self.cmd)
            self._emit("OK X")
        elif c == "W":
            self.wd_ms = int(args[0]); self._emit("OK W")
        elif c == "?":
            self._emit("READY track v3 sim")

    def _run(self):
        last_ctl = time.monotonic()
        while self.running:
            with self.cmd_lock:
                lines = list(self.pending); self.pending.clear()
            for line in lines:
                self._handle(line)
            self._physics()
            now = time.monotonic()
            if self.have_target and self.wd_ms and (now - self.last_cmd) * 1000 > self.wd_ms:
                self._hold(); self._emit("WD")
            if now - last_ctl >= 0.01:
                dt = min(now - last_ctl, 0.05)
                last_ctl = now
                if self.have_target:
                    self._slew(dt)
                    for i in range(2):
                        self._backlash(i, dt)
                        self._control(i, dt)
                else:
                    for i in range(2):
                        self.motors[i].stop(); self.ax[i].prev = self.counts(i)
                        self.ax[i].pwm = 0; self.ax[i].sat = False
                at_goal = self.cmd == self.goal and self.bl_vel == [0.0, 0.0]
                settled = int((not self.have_target) or
                              (at_goal and self.ax[0].parked and self.ax[1].parked))
                sat = int(self.ax[0].sat) | (int(self.ax[1].sat) << 1)
                self._emit(f"P {self.pos_deg(0):.3f} {self.pos_deg(1):.3f} "
                           f"{self.goal[0]:.3f} {self.goal[1]:.3f} {self.cmd[0]:.3f} {self.cmd[1]:.3f} "
                           f"{self.cmd_vel[0]:.2f} {self.cmd_vel[1]:.2f} "
                           f"{self.ax[0].pwm} {self.ax[1].pwm} {settled} {sat}")
            time.sleep(0.001)


class SimCamera:
    """Same API as camera.ThreadedCamera."""

    def __init__(self, world, w=config.FRAME_W, h=config.FRAME_H, fps=30):
        self.world, self.w, self.h, self.fps = world, w, h, fps
        # camera off to the side and above the gimbal, looking at the wall center
        self.cam_pos = np.array([0.45, 0.25, -0.35])
        fwd = np.array([0.0, 0.0, WALL_D]) - self.cam_pos
        fwd /= np.linalg.norm(fwd)
        right = np.cross([0, 1, 0], fwd)
        right /= np.linalg.norm(right)
        up = np.cross(fwd, right)
        self.R = np.stack([right, -up, fwd])   # world -> camera (x right, y down, z fwd)
        self.K = np.array([[1000, 0, w / 2], [0, 1000, h / 2], [0, 0, 1]], dtype=float)

        rng = np.random.default_rng(0)
        bg = np.full((h, w, 3), 95, np.uint8)
        bg = cv2.add(bg, rng.integers(0, 12, (h, w, 3), dtype=np.uint8))
        self.dots_px = np.array([self.project([x, y, WALL_D]) for x, y in DOTS_WORLD])
        for p in self.dots_px:
            cv2.circle(bg, tuple(int(round(c)) for c in p), 9, (20, 20, 20), -1)
        cv2.rectangle(bg, (60, 60), (160, 140), (60, 60, 140), -1)  # dull red distractor
        if SUNNY_WINDOW:  # warm sunlit blinds, like a real room with no exposure control
            for y in range(40, 680, 22):
                cv2.rectangle(bg, (1100, y), (1250, y + 14), (175, 215, 252), -1)
        self.bg = bg

        self._lock = threading.Lock()
        self._frame, self._t, self._seq = None, 0.0, 0
        self._running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def project(self, p_world):
        pc = self.R @ (np.asarray(p_world, float) - self.cam_pos)
        uvw = self.K @ pc
        return uvw[:2] / uvw[2]

    def laser_world(self, out):
        yaw = math.radians(out[0] + self.world.yaw_offset)
        el = math.radians(out[1] + self.world.tilt_offset - TILT_LEVEL)
        d = np.array([math.sin(yaw) * math.cos(el), math.sin(el), math.cos(yaw) * math.cos(el)])
        if d[2] <= 0.05:
            return None
        return d * (WALL_D / d[2])

    def _out_at(self, t):
        with self.world.lock:
            hist = list(self.world.out_hist)
        if not hist:
            return np.zeros(2)
        for ti, o in reversed(hist):
            if ti <= t:
                return o
        return hist[0][1]

    def _loop(self):
        period = 1.0 / self.fps
        while self._running:
            t = time.monotonic()
            frame = self.bg.copy()
            visible = self.world.laser_on
            if self.world.dropout and (random.random() < self.world.dropout
                                       or (t % 3.0) < 0.5):   # flicker + 0.5 s blackout every 3 s
                visible = False
            if visible:
                pw = self.laser_world(self._out_at(t - self.world.cam_latency))
                if pw is not None:
                    px = self.project(pw)
                    if 0 <= px[0] < self.w and 0 <= px[1] < self.h:
                        c = (int(round(px[0] * 4)), int(round(px[1] * 4)))
                        if WEAK_LASER:   # small dim dot, like a cheap laser in a lit room
                            cv2.circle(frame, c, 3 * 4, (120, 125, 235), -1, cv2.LINE_AA, shift=2)
                        else:
                            cv2.circle(frame, c, 6 * 4, (40, 40, 255), -1, cv2.LINE_AA, shift=2)
                            cv2.circle(frame, c, 2 * 4, (230, 230, 255), -1, cv2.LINE_AA, shift=2)
            with self._lock:
                self._frame, self._t = frame, time.monotonic()
                self._seq += 1
            time.sleep(max(0.0, period - (time.monotonic() - t)))

    def read(self):
        with self._lock:
            return self._frame, self._t, self._seq

    def close(self):
        self._running = False

    # ground truth for testing
    def true_wall_uv(self, out):
        """Laser position in wall (u,v) coords for given output angles."""
        pw = self.laser_world(out)
        x, y = pw[0], pw[1]
        tl, br = DOTS_WORLD[0], DOTS_WORLD[2]
        return np.array([(x - tl[0]) / (br[0] - tl[0]), (tl[1] - y) / (tl[1] - br[1])])
