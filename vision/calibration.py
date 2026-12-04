"""Startup calibration.

Two maps are learned every time the system starts:

1. WallFrame: image pixels <-> wall coordinates (u, v), via a homography from the
   4 reference dots you put on the wall (TL, TR, BR, BL). (0,0) = TL dot,
   (1,1) = BR dot. Paths are defined in this frame, so they are true shapes on
   the wall even if the phone looks at it at an angle.

2. MotorMap: gimbal angles <-> wall coordinates, learned by sweeping the laser
   over a grid and watching where the dot lands. This is the feedforward model
   that lets the vision loop know "roughly how to command the inner loop". It
   absorbs the boot-pose zero, gimbal geometry and camera placement in one go.
"""

import json
import os
import time

import cv2
import numpy as np

import config
from camera import detect_laser


# --------------------------------------------------------------------------- wall frame
class WallFrame:
    def __init__(self, dots_px):
        self.dots_px = np.asarray(dots_px, dtype=np.float32).reshape(4, 2)
        wall = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], dtype=np.float32)
        self.H = cv2.getPerspectiveTransform(self.dots_px, wall)
        self.H_inv = np.linalg.inv(self.H)

    def px_to_wall(self, pts):
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts, self.H).reshape(-1, 2)

    def wall_to_px(self, pts):
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(pts, self.H_inv).reshape(-1, 2)

    def roi_mask(self, shape, margin=config.ROI_MARGIN):
        m = margin
        quad = self.wall_to_px([[-m, -m], [1 + m, -m], [1 + m, 1 + m], [-m, 1 + m]])
        mask = np.zeros(shape[:2], dtype=np.uint8)
        cv2.fillConvexPoly(mask, quad.astype(np.int32), 1)
        return mask.astype(bool)

    def save(self, path):
        with open(path, "w") as f:
            json.dump({"dots_px": self.dots_px.tolist()}, f, indent=2)

    @staticmethod
    def load(path):
        if not os.path.exists(path):
            return None
        with open(path) as f:
            return WallFrame(json.load(f)["dots_px"])


# --------------------------------------------------------------------------- 2D polynomial map
class PolyMap:
    """Least-squares 2D->2D map, quadratic if there are enough points, else affine."""

    def __init__(self, src, dst, quadratic=True):
        src = np.asarray(src, dtype=np.float64)
        dst = np.asarray(dst, dtype=np.float64)
        self.mu = src.mean(axis=0)
        self.sd = src.std(axis=0) + 1e-9
        self.quadratic = quadratic and len(src) >= 9
        A = self._features(src)
        self.coef, *_ = np.linalg.lstsq(A, dst, rcond=None)
        self.residuals = dst - A @ self.coef

    def _features(self, x):
        x = (np.atleast_2d(x) - self.mu) / self.sd
        a, b = x[:, 0], x[:, 1]
        cols = [np.ones_like(a), a, b]
        if self.quadratic:
            cols += [a * a, a * b, b * b]
        return np.stack(cols, axis=1)

    def __call__(self, x):
        out = self._features(x) @ self.coef
        return out[0] if np.ndim(x) == 1 else out

    @property
    def rms(self):
        return float(np.sqrt((self.residuals ** 2).sum(axis=1).mean()))


class MotorMap:
    def __init__(self, angles, wall_pts):
        self.angles = np.asarray(angles, dtype=np.float64)
        self.wall_pts = np.asarray(wall_pts, dtype=np.float64)
        self.fwd = PolyMap(self.angles, self.wall_pts)   # (yaw, tilt) -> (u, v)
        self.inv = PolyMap(self.wall_pts, self.angles)   # (u, v) -> (yaw, tilt)

    def to_angles(self, uv):
        return self.inv(np.asarray(uv, dtype=np.float64))

    def to_wall(self, angles):
        return self.fwd(np.asarray(angles, dtype=np.float64))

    def summary(self):
        kind = "quadratic" if self.fwd.quadratic else "affine"
        return (f"{kind} fit on {len(self.angles)} points | "
                f"fwd rms {self.fwd.rms * 100:.2f}% of dot span | inv rms {self.inv.rms:.3f} deg")

    def save(self, path, latency):
        with open(path, "w") as f:
            json.dump({"angles": self.angles.tolist(), "wall": self.wall_pts.tolist(),
                       "latency_s": latency, "time": time.ctime()}, f, indent=2)


# --------------------------------------------------------------------------- measurement helpers
def _median_frames(cam, n, t_after, tick=None, timeout=3.0):
    """Median of n distinct frames captured after time t_after (kills noise and flicker)."""
    frames, last_seq = [], -1
    t0 = time.monotonic()
    timeout = max(timeout, t_after - t0 + 3.0)
    while len(frames) < n and time.monotonic() - t0 < timeout:
        frame, t, seq = cam.read()
        if tick:
            tick(frame)
        if frame is None or seq == last_seq or t < t_after:
            time.sleep(0.005)
            continue
        last_seq = seq
        frames.append(frame)
    if not frames:
        return None
    return np.median(np.stack(frames), axis=0).astype(np.uint8)


def measure_spot(cam, gimbal, wall, tick=None):
    """Laser position by DIFFERENCING: grab the scene with the laser off, then on. The only
    thing that changes is the dot, so windows, lamps and red objects cancel out.
    Returns (wall uv, encoder angles, pixel) or None."""
    lag = max(config.CAMERA_LATENCY_S + 0.1, config.CAPTURE_WAIT_S)   # wait out camera lag
    n = config.SAMPLES_PER_POINT
    gimbal.laser(False)
    off = _median_frames(cam, n, time.monotonic() + lag, tick)
    gimbal.laser(True)
    on = _median_frames(cam, n, time.monotonic() + lag, tick)
    eff = gimbal.effective_now()
    if off is None or on is None or eff is None:
        return None
    diff = cv2.subtract(on, off)                      # saturating: only what got brighter
    px, peak = detect_laser(diff, _cal_mask(wall, diff.shape), min_score=config.DIFF_MIN_SCORE)
    if px is None:
        return None
    return wall.px_to_wall(px)[0], eff, np.array(px), peak


_MASKS = {}


def _cal_mask(wall, shape):
    """Only accept the dot around the wall dots (not reflections elsewhere) and not at the
    image border (where a dot that left the frame shows up as edge glow)."""
    key = (id(wall), shape[:2])
    if key not in _MASKS:
        m = wall.roi_mask(shape, margin=config.CAL_ROI_MARGIN)
        b = config.BORDER_PX
        m[:b, :] = m[-b:, :] = False
        m[:, :b] = m[:, -b:] = False
        _MASKS[key] = m
    return _MASKS[key]


def _visit(cam, gimbal, wall, yaw, tilt, tick, log):
    if not config.BACKLASH_COMP:
        # come in from the same side every time so the gear slack is always taken up the
        # same way: the map is then consistent even with sloppy gears
        a = config.CAL_APPROACH_DEG
        gimbal.set_target(yaw - a, tilt - a)
        gimbal.wait_settled()
    gimbal.set_target(yaw, tilt)
    if not gimbal.wait_settled():
        log(f"  ({yaw:6.2f}, {tilt:6.2f}) did not settle, sampling anyway")
    res = measure_spot(cam, gimbal, wall, tick=tick)
    if res is None:
        log(f"  ({yaw:6.2f}, {tilt:6.2f}) laser not seen")
        return None
    uv, ang, px, peak = res
    log(f"  ({ang[0]:6.2f}, {ang[1]:6.2f}) deg -> wall ({uv[0]:.3f}, {uv[1]:.3f})  "
        f"px ({px[0]:.0f}, {px[1]:.0f})  strength {peak:.0f}")
    return ang, uv, px


def _not_collinear(pts):
    if len(pts) < 3:
        return False
    p = np.asarray(pts) - np.mean(pts, axis=0)
    s = np.linalg.svd(p, compute_uv=False)
    return s[1] > 1e-3 * max(s[0], 1e-9)


def measure_latency(cam, gimbal, wall, motor_map, start_px, tick=None, step_deg=3.0):
    """Step the yaw out and back; latency = (first frame showing the dot moved) - (first
    encoder telemetry showing motion). Detection is gated around the dot's known position."""
    from camera import detect_laser_near
    s = gimbal.get_state()
    if s is None:
        return None
    base = np.array([s.goal_yaw, s.goal_tilt])
    ang0 = np.array([s.yaw, s.tilt])
    p_a = wall.wall_to_px([motor_map.to_wall(ang0)])[0]
    p_b = wall.wall_to_px([motor_map.to_wall(ang0 + [step_deg, 0.0])])[0]
    step_px = float(np.linalg.norm(p_b - p_a))
    radius = int(step_px + 60)
    thresh_px = max(step_px * 0.4 / step_deg, 2.0)   # 0.4 deg of motion
    results = []
    for goal in (base + [step_deg, 0.0], base):
        st0 = gimbal.get_state()
        gimbal.set_target(*goal)
        t_cmd = time.monotonic()
        t_enc = t_cam = ref_px = None
        last_seq = -1
        while time.monotonic() - t_cmd < 2.5 and (t_enc is None or t_cam is None):
            st = gimbal.get_state()
            if t_enc is None and st and abs(st.yaw - st0.yaw) > 0.4:
                t_enc = st.t
            frame, t, seq = cam.read()
            if tick:
                tick(frame)
            if frame is None or seq == last_seq:
                time.sleep(0.002)
                continue
            last_seq = seq
            px, _ = detect_laser_near(frame, start_px, radius)
            if px is None:
                continue
            if ref_px is None:
                ref_px = np.array(px)
            elif t_cam is None and np.linalg.norm(np.array(px) - ref_px) > thresh_px:
                t_cam = t
        gimbal.wait_settled()
        time.sleep(0.3)
        if t_enc and t_cam and t_cam > t_enc:
            results.append(t_cam - t_enc)
    if not results:
        return None
    return float(np.clip(np.median(results), 0.02, 0.5))


def measure_backlash(cam, gimbal, wall, start_pose, tick=None, log=print):
    """Per axis: approach the start pose from below and from above and see how far apart the
    dot lands; continue down 3 deg (slack stays taken up) for the px-per-degree scale.
    Returns play in degrees per axis (laser side lags the motor by this on reversal)."""
    p = np.array(start_pose, dtype=float)
    d = config.BL_PROBE_DEG
    play = [0.0, 0.0]

    def go(q):
        gimbal.set_target(*q)
        gimbal.wait_settled()

    for i, name in ((0, "yaw"), (1, "tilt")):
        e = np.zeros(2)
        e[i] = 1.0
        go(p - d * e); go(p)
        a = measure_spot(cam, gimbal, wall, tick)        # slack on the + side
        go(p + d * e); go(p)
        b = measure_spot(cam, gimbal, wall, tick)        # slack on the - side
        go(p - 3.0 * e)
        c = measure_spot(cam, gimbal, wall, tick)        # still - side, 3 deg lower
        if a is None or b is None or c is None:
            play[i] = config.BL_DEFAULT[i]
            log(f"  {name}: laser not seen during backlash probe, using default {play[i]:.1f} deg")
            continue
        scale = (c[2] - b[2]) / -3.0                     # px per degree along this axis
        s2 = float(scale @ scale)
        if s2 < 1.0:
            log(f"  {name}: dot didn't move with the axis, assuming 0 backlash")
            continue
        # laser moved (b - a) = motor moved (b - a) + play; the motor parks anywhere within
        # its tolerance, so subtract the actual encoder difference, not the commanded one
        bl = float((b[2] - a[2]) @ scale) / s2 - float(b[1][i] - a[1][i])
        if np.sqrt(s2) < 10 or not (0.0 <= bl < config.BL_MAX_DEG):
            play[i] = config.BL_DEFAULT[i]
            log(f"  {name} backlash reading unreliable ({bl:.2f} deg, {np.sqrt(s2):.0f} px/deg), "
                f"using default {play[i]:.1f} deg")
            continue
        play[i] = float(bl)
        log(f"  {name} backlash {play[i]:.2f} deg  ({np.sqrt(s2):.0f} px/deg)")
    go(p - d); go(p)                                     # end with slack on + for both axes
    gimbal.set_play(play)
    return play


def _reject_outliers(angles, pts, log):
    """Refit once without points whose residual is far above the rest (bad detections)."""
    mm = MotorMap(angles, pts)
    r = np.linalg.norm(mm.fwd.residuals, axis=1)
    lim = max(3.0 * np.median(r), 0.01)
    keep = r <= lim
    if keep.sum() < len(r) and keep.sum() >= 9:
        log(f"  dropped {int((~keep).sum())} outlier point(s) (bad detections)")
        mm = MotorMap(np.asarray(angles)[keep], np.asarray(pts)[keep])
    return mm


def calibrate_motor_map(cam, gimbal, wall, start_pose, tick=None, log=print):
    """Coarse 3x3 sweep around start_pose -> affine fit -> fine grid over the dots -> quadratic."""
    angles, pts, pxs = [], [], []

    if config.BACKLASH_COMP:
        log("Calibration 0/3: measuring gear backlash")
        measure_backlash(cam, gimbal, wall, start_pose, tick=tick, log=log)

    log("Calibration 1/3: coarse sweep around start pose")
    sy, st = config.COARSE_SPAN
    for j, dt in enumerate((-st, 0.0, st)):
        row = (-sy, 0.0, sy) if j % 2 == 0 else (sy, 0.0, -sy)  # serpentine
        for dy in row:
            r = _visit(cam, gimbal, wall, start_pose[0] + dy, start_pose[1] + dt, tick, log)
            if r:
                angles.append(r[0])
                pts.append(r[1])
                pxs.append(r[2])

    if len(pts) < 4 or not _not_collinear(pts):
        raise RuntimeError("Laser seen at too few coarse points. Jog the laser onto the wall "
                           "near the dots, check exposure / LASER_MIN_SCORE, and retry.")

    coarse = PolyMap(pts, angles, quadratic=False)
    log("Calibration 2/3: fine grid over the dot area")
    n, m = config.FINE_GRID_N, config.FINE_MARGIN
    grid = np.linspace(-m, 1 + m, n)
    for j, v in enumerate(grid):
        us = grid if j % 2 == 0 else grid[::-1]
        for u in us:
            yaw, tilt = coarse(np.array([u, v]))
            r = _visit(cam, gimbal, wall, yaw, tilt, tick, log)
            if r:
                angles.append(r[0])
                pts.append(r[1])
                pxs.append(r[2])

    mm = _reject_outliers(angles, pts, log)
    log("  " + mm.summary())
    if len(mm.angles) < config.CAL_MIN_POINTS:
        raise RuntimeError(f"Only {len(mm.angles)} calibration points seen; keep the dot on the wall and retry.")
    if mm.fwd.rms > config.CAL_WARN_RMS:
        log(f"  WARNING: rough calibration ({mm.fwd.rms * 100:.1f}%). Clicks still converge via the "
            "camera; paths will be less accurate. Check the gear mesh / set screws.")
    if mm.fwd.rms > config.CAL_MAX_RMS:
        raise RuntimeError(
            f"Calibration fit is poor ({mm.fwd.rms * 100:.1f}% of dot span, limit "
            f"{config.CAL_MAX_RMS * 100:.0f}%). The laser was probably mis-detected: press m in the "
            "jog view to see the detector, keep the dot on the wall, and retry.")

    log("Calibration 3/3: measuring camera latency")
    gimbal.set_target(*mm.to_angles([0.5, 0.5]))
    gimbal.wait_settled()
    time.sleep(0.4)
    centre = measure_spot(cam, gimbal, wall, tick=tick)
    lat = None
    if centre is not None:
        lat = measure_latency(cam, gimbal, wall, mm, centre[2], tick=tick)
    if lat is None:
        lat = config.CAMERA_LATENCY_S
        log(f"  latency measurement failed, using default {lat * 1000:.0f} ms")
    else:
        log(f"  camera latency ~{lat * 1000:.0f} ms")
    return mm, lat
