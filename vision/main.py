"""Vision-guided laser tracking: laptop outer loop.

    python main.py --port COM5 --camera 1          # Windows
    python main.py --port /dev/cu.usbserial-0001 --camera 1   # macOS
    python main.py --list-cameras                 # find Camo's index
    python main.py --sim                          # no hardware, simulated rig

Startup sequence (runs every launch):
  1. connect to ESP32 (resets it -> encoders zero at the current pose), push gains, laser on
  2. wall dots: reuse saved ones (Enter) or click TL, TR, BR, BL (r to redo)
  3. jog: move the laser onto the wall near the dots, Enter to start auto-calibration
  4. auto-calibration: coarse sweep, fine grid over the dots, latency measurement
  5. run: follow paths with vision correction
"""

import argparse
import csv
import json
import os
import sys
import time

import cv2
import numpy as np

import config
from calibration import WallFrame, calibrate_motor_map
from camera import ThreadedCamera, detect_laser, list_cameras, mask_view
from controller import OuterLoop, VectorSlew
from gimbal import GimbalLink
from paths import PATHS, PathRunner, circle

HERE = os.path.dirname(os.path.abspath(__file__))
DOTS_FILE = os.path.join(HERE, "wall_dots.json")
CAL_FILE = os.path.join(HERE, "last_calibration.json")
LOG_DIR = os.path.join(HERE, "logs")
WIN = "laser tracker"

GREEN, RED, BLUE, YELLOW, WHITE = (0, 220, 0), (0, 0, 255), (255, 140, 0), (0, 220, 255), (255, 255, 255)


# --------------------------------------------------------------------------- small UI helper
class UI:
    def __init__(self, headless):
        self.headless = headless
        self.click = None
        if not headless:
            cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(WIN, config.FRAME_W, config.FRAME_H)
            cv2.setMouseCallback(WIN, self._on_mouse)
            try:
                cv2.setWindowProperty(WIN, cv2.WND_PROP_TOPMOST, 1)  # don't hide behind the terminal
            except Exception:
                pass

    def _on_mouse(self, event, x, y, flags, param):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.click = (x, y)

    def take_click(self):
        c, self.click = self.click, None
        return c

    def show(self, img, lines=()):
        """Draw text lines and show. Returns the key pressed (or -1)."""
        if self.headless:
            return -1
        img = img.copy()
        for i, line in enumerate(lines):
            y = 28 + 26 * i
            cv2.putText(img, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, line, (12, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, WHITE, 1, cv2.LINE_AA)
        cv2.imshow(WIN, img)
        return cv2.waitKey(1) & 0xFF


def wait_frame(cam):
    t0 = time.monotonic()
    while time.monotonic() - t0 < 5:
        f, t, s = cam.read()
        if f is not None:
            return f
        time.sleep(0.02)
    raise RuntimeError("No frames from camera.")


def draw_dots(img, wall, color=YELLOW):
    pts = wall.dots_px.astype(int)
    cv2.polylines(img, [pts.reshape(-1, 1, 2)], True, color, 1, cv2.LINE_AA)
    for name, p in zip(("TL", "TR", "BR", "BL"), pts):
        cv2.circle(img, tuple(p), 6, color, 2)
        cv2.putText(img, name, (p[0] + 8, p[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)


# --------------------------------------------------------------------------- startup stages
def stage_motors(gimbal, ff_file):
    """Measure each motor's friction + speed-per-PWM on the ESP32 (K), push it as
    feedforward, and cap the slew speed at half the slower motor's top speed."""
    print(f"Moving to HOME {config.HOME}...")
    gimbal.set_target(*config.HOME)
    if not gimbal.wait_settled(timeout=15):
        print("  (did not fully settle at HOME, continuing)")
    res = {}
    if config.CHARACTERIZE:
        print("Motor test: each axis runs out and back at two speeds (~5 s)...")
        res = gimbal.characterize()
        good = {k: v for k, v in res.items() if v["ok"]}
        if len(good) == 2:
            with open(ff_file, "w") as f:
                json.dump(good, f, indent=2)
        else:
            for k in ("Y", "P"):
                if k not in good:
                    why = res.get(k, {}).get("reason", "no reply")
                    hint = {"travel": "moved > 45 deg (motor fast or loose)",
                            "nomove": "encoder saw no motion (power / wiring / encoder)",
                            "flat": "speed didn't rise with PWM (motor supply sagging?)"}.get(why, why)
                    print(f"  motor test failed on {'yaw' if k == 'Y' else 'tilt'}: {hint}")
            res = good
    if len(res) < 2 and os.path.exists(ff_file):
        with open(ff_file) as f:
            cached = json.load(f)
        for k, v in cached.items():
            if k not in res:
                res[k] = v
                gimbal.send_ff(k, v)
                print(f"  using cached {os.path.basename(ff_file)} for {k}")
    if len(res) < 2:
        print("  no motor data for an axis: running with friction-only feedforward (slower, still safe)")
    vmax = config.SLEW_VMAX
    for k, v in res.items():
        name = "yaw " if k == "Y" else "tilt"
        print(f"  {name}: friction {v['f0p']:.0f}/{v['f0n']:.0f} PWM, "
              f"top speed {v['vmaxp']:.0f}/{v['vmaxn']:.0f} deg/s (+/-)")
        vmax = min(vmax, 0.5 * min(v["vmaxp"], v["vmaxn"]))
    gimbal.set_slew(vmax)
    print(f"  slew limit {vmax:.1f} deg/s, {config.SLEW_ACCEL:.0f} deg/s^2")
    print("Returning to HOME...")
    gimbal.set_target(*config.HOME)
    gimbal.wait_settled(timeout=15)



def stage_wall(ui, cam, force_redo, preset=None):
    if preset is not None:
        return WallFrame(preset)
    wall = None if force_redo else WallFrame.load(DOTS_FILE)
    if wall is not None and not ui.headless:
        while True:
            img = wait_frame(cam).copy()
            draw_dots(img, wall)
            k = ui.show(img, ["Saved wall dots shown. ENTER = keep, r = re-click"])
            if k in (13, 10):
                return wall
            if k == ord("r"):
                break
    elif wall is not None:
        return wall

    if ui.headless:
        raise RuntimeError("No saved wall dots and headless mode; run with a window once.")
    clicks, names = [], ["TOP-LEFT", "TOP-RIGHT", "BOTTOM-RIGHT", "BOTTOM-LEFT"]
    while True:
        img = wait_frame(cam).copy()
        c = ui.take_click()
        if c and len(clicks) < 4:
            clicks.append(c)
        for i, p in enumerate(clicks):
            cv2.circle(img, p, 6, YELLOW, 2)
            cv2.putText(img, names[i][:2], (p[0] + 8, p[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, YELLOW, 1)
        msg = (f"Click the {names[len(clicks)]} dot  (u = undo)" if len(clicks) < 4
               else "ENTER = accept, u = undo")
        k = ui.show(img, [msg])
        if k == ord("u") and clicks:
            clicks.pop()
        if k in (13, 10) and len(clicks) == 4:
            wall = WallFrame(clicks)
            wall.save(DOTS_FILE)
            return wall


def stage_jog(ui, cam, gimbal, wall):
    """Let the user nudge the laser onto the wall. Returns the start pose."""
    pose = list(config.HOME)
    gimbal.set_target(*pose)
    if ui.headless:
        gimbal.wait_settled(timeout=8)
        return tuple(pose)
    help_ = "a/d yaw  w/s tilt (1 deg)  A/D W/S (0.2 deg)  ENTER = auto-calibrate"
    jog_roi = wall.roi_mask(wait_frame(cam).shape)   # only look near the dots (ignore windows)
    while True:
        frame = wait_frame(cam)
        img = frame.copy()
        draw_dots(img, wall)
        px, peak = detect_laser(frame, jog_roi)
        if px:
            cv2.circle(img, (int(px[0]), int(px[1])), 12, RED, 2)
        k = ui.show(img, [help_, f"target yaw {pose[0]:.1f}  tilt {pose[1]:.1f}   "
                                 f"laser {'SEEN' if px else 'not seen'} (score {peak:.0f})"])
        step = {ord("a"): (-1, 0), ord("d"): (1, 0), ord("w"): (0, 1), ord("s"): (0, -1),
                ord("A"): (-.2, 0), ord("D"): (.2, 0), ord("W"): (0, .2), ord("S"): (0, -.2)}.get(k)
        if step:
            pose[0] += step[0]
            pose[1] += step[1]
            gimbal.set_target(*pose)
        if k in (13, 10):
            gimbal.wait_settled()
            return tuple(pose)
        if k == ord("q"):
            raise KeyboardInterrupt


def stage_calibrate(ui, cam, gimbal, wall, start_pose):
    lines = []

    def log(msg):
        print(msg)
        lines.append(msg)

    def tick(frame):
        if frame is not None and not ui.headless:
            img = frame.copy()
            draw_dots(img, wall)
            ui.show(img, ["AUTO-CALIBRATING..."] + lines[-6:])

    t0 = time.monotonic()
    mm, lat = calibrate_motor_map(cam, gimbal, wall, start_pose, tick=tick, log=log)
    mm.save(CAL_FILE, lat)
    print(f"Calibration done in {time.monotonic() - t0:.1f} s")
    return mm, lat


# --------------------------------------------------------------------------- run loop
def run(ui, cam, gimbal, wall, mm, lat, args):
    loop = OuterLoop(mm, wall, lat)
    path = PathRunner(circle, "circle")
    frame0 = wait_frame(cam)
    roi = wall.roi_mask(frame0.shape)
    show_mask = False
    laser = True

    os.makedirs(LOG_DIR, exist_ok=True)
    log_path = os.path.join(LOG_DIR, time.strftime("run_%Y%m%d_%H%M%S.csv"))
    logf = open(log_path, "w", newline="")
    log = csv.writer(logf)
    log.writerow(["t", "path", "des_u", "des_v", "meas_u", "meas_v", "err_u", "err_v",
                  "cmd_yaw", "cmd_tilt", "enc_yaw", "enc_tilt", "bias_u", "bias_v", "learning"])

    # headless: cycle through the requested paths for --duration seconds
    schedule = None
    if args.headless:
        keys = [ord(c) for c in args.paths.split(",")]
        schedule = [(k, args.duration / len(keys)) for k in keys]
        results = {}

    last_seq = -1
    t_start = time.monotonic()
    seg_start, seg_idx = t_start, 0
    if schedule:
        path.set(PATHS[schedule[0][0]][1], PATHS[schedule[0][0]][0])

    # The command stream runs on the gimbal's own 100 Hz thread:
    #   path point -> minus vision bias -> motor map -> laptop slew limiter -> serial.
    # This loop only does vision (camera rate) and drawing.
    st0 = gimbal.get_state()
    slew = VectorSlew((st0.cmd_yaw, st0.cmd_tilt),
                      gimbal.inner_vmax * config.OUTER_SLEW_FRACTION,
                      config.SLEW_ACCEL * config.OUTER_SLEW_FRACTION)
    last_cmd = [np.array(slew.pos)]

    st0 = gimbal.get_state()
    eff0 = gimbal.effective_now()
    slew.pos = [float(eff0[0]), float(eff0[1])]          # the limiter works in laser-side angles

    def command_fn(now):
        # laser-side angles; the ESP32 adds the backlash offset itself
        pos, vel = slew.step(loop.command(path.step(now)), now)
        last_cmd[0] = np.array(pos)
        return pos[0], pos[1], vel[0], vel[1]    # goal + goal velocity to the ESP32

    gimbal.command_fn = command_fn

    try:
        while True:
            now = time.monotonic()
            desired = path.current
            cmd = last_cmd[0]

            frame, ft, seq = cam.read()
            if seq == last_seq:
                time.sleep(0.003)
                continue
            last_seq = seq
            loop.vision_update(frame, ft, gimbal, path, roi)

            st = gimbal.get_state()
            m = loop.last_meas_uv
            e = loop.last_err if m is not None else None
            log.writerow([f"{now - t_start:.3f}", path.name, f"{desired[0]:.4f}", f"{desired[1]:.4f}",
                          *(f"{x:.4f}" for x in (m if m is not None else (np.nan, np.nan))),
                          *(f"{x:.4f}" for x in (e if e is not None else (np.nan, np.nan))),
                          f"{cmd[0]:.3f}", f"{cmd[1]:.3f}",
                          *(f"{x:.3f}" for x in ((st[0], st[1]) if st else (np.nan, np.nan))),
                          f"{loop.bias[0]:.4f}", f"{loop.bias[1]:.4f}", int(loop.learning)])

            if schedule:
                key, dur = schedule[seg_idx]
                if now - seg_start > 1.5 and e is not None:     # skip the transient
                    results.setdefault(path.name, []).append(np.linalg.norm(e))
                if now - seg_start > dur:
                    seg_idx += 1
                    if seg_idx >= len(schedule):
                        break
                    seg_start = now
                    nk = schedule[seg_idx][0]
                    path.set(PATHS[nk][1], PATHS[nk][0])
                continue

            # ------------------------------------------------ draw
            img = mask_view(frame, roi) if show_mask else frame.copy()
            draw_dots(img, wall)
            for p in wall.wall_to_px(mm.wall_pts).astype(int):      # where calibration saw the dot
                cv2.circle(img, tuple(p), 3, YELLOW, -1)
            poly = wall.wall_to_px(path.polyline()).astype(np.int32)
            cv2.polylines(img, [poly.reshape(-1, 1, 2)], False, GREEN, 1, cv2.LINE_AA)
            d_px = wall.wall_to_px([desired])[0].astype(int)
            cv2.drawMarker(img, tuple(d_px), GREEN, cv2.MARKER_CROSS, 18, 2)
            est = loop.estimate_now(gimbal)
            if est is not None:                              # blue: estimate, always there
                cv2.circle(img, tuple(wall.wall_to_px([est])[0].astype(int)), 5, BLUE, -1)
            if loop.last_meas_uv is not None:                # red: what the camera sees
                cv2.circle(img, tuple(int(v) for v in loop.last_meas_px), 10, RED, 2)
            span_px = np.linalg.norm(wall.dots_px[1] - wall.dots_px[0])
            lines = [
                f"path: {path.name}{' (paused)' if path.paused else ''}   lap {path.period:.1f}s   "
                f"size {path.scale:.2f}",
                f"red dot -> target err: {loop.rms_err * 100:.1f}% of dot span (~{loop.rms_err * span_px:.1f}px)   "
                f"latency {loop.latency * 1000:.0f}ms",
                f"bias: ({loop.bias[0] * 100:+.1f}, {loop.bias[1] * 100:+.1f})%   "
                f"cmd ({cmd[0]:.2f}, {cmd[1]:.2f}) deg   tx {gimbal.send_rate:.0f} Hz   "
                f"vision {'LEARNING' if loop.learning else 'frozen'}   "
                f"red dot {'SEEN' if loop.red_lost_for < 0.1 else f'LOST {loop.red_lost_for:.1f}s (blue = estimate)'}",
                (f"inner: pwm ({st.pwm_yaw:+4d},{st.pwm_tilt:+4d})  "
                 f"follow err ({st.cmd_yaw - st.yaw:+.2f},{st.cmd_tilt - st.tilt:+.2f}) deg  "
                 f"v ({st.v_yaw:+.1f},{st.v_tilt:+.1f})  {'SATURATED' if st.sat else ''}")
                if st else "inner: no telemetry",
                "0-6 paths | click=point | +/- speed | ,/. size | space pause | [/] latency",
                "b reset bias | m mask | l laser | c recalibrate | q quit",
            ]
            k = ui.show(img, lines)
            c = ui.take_click()
            if c:
                # keep clicks inside (a little beyond) the calibrated dot area: outside it the
                # motor map is extrapolating and gets unreliable fast
                path.fixed_point = np.clip(wall.px_to_wall(c)[0], -0.1, 1.1)
                path.name = "point"
            if k in PATHS:
                path.set(PATHS[k][1], PATHS[k][0])
            elif k in (ord("+"), ord("=")):
                path.period = max(2.0, path.period / 1.25)
            elif k == ord("-"):
                path.period = min(60.0, path.period * 1.25)
            elif k == ord("."):
                path.scale = min(0.5, path.scale + 0.03)
            elif k == ord(","):
                path.scale = max(0.05, path.scale - 0.03)
            elif k == ord(" "):
                path.paused = not path.paused
            elif k == ord("["):
                loop.latency = max(0.0, loop.latency - 0.01)
            elif k == ord("]"):
                loop.latency += 0.01
            elif k == ord("b"):
                loop.reset_bias()
            elif k == ord("m"):
                show_mask = not show_mask
            elif k == ord("l"):
                laser = not laser
                gimbal.laser(laser)
            elif k == ord("c"):
                return "recalibrate"
            elif k == ord("q"):
                return "quit"
    finally:
        gimbal.command_fn = None
        if gimbal.target is not None:
            gimbal.set_target(*gimbal.target)   # freeze at the last command
        logf.close()
        print(f"Log written to {log_path}")
        if schedule:
            span = "of dot span"
            print("\nTracking error (camera-measured RMS, after 1.5 s transient):")
            for name, errs in results.items():
                errs = np.array(errs)
                print(f"  {name:10s} rms {np.sqrt((errs ** 2).mean()) * 100:5.2f}% {span}   "
                      f"max {errs.max() * 100:5.2f}%   n={len(errs)}")
            print(f"  final bias ({loop.bias[0] * 100:+.2f}, {loop.bias[1] * 100:+.2f})%")
    return "quit"


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="ESP32 serial port (COM5, /dev/cu.usbserial-..., /dev/ttyUSB0)")
    ap.add_argument("--camera", type=int, default=config.CAMERA_INDEX, help="camera index for Camo")
    ap.add_argument("--backend", choices=["msmf", "dshow", "any"], default=config.CAMERA_BACKEND,
                    help="Windows camera API (Camo needs msmf)")
    ap.add_argument("--list-cameras", action="store_true")
    ap.add_argument("--redo-dots", action="store_true", help="ignore saved wall dots")
    ap.add_argument("--sim", action="store_true", help="simulated rig, no hardware")
    ap.add_argument("--headless", action="store_true", help="no window (testing)")
    ap.add_argument("--duration", type=float, default=30.0, help="headless run length (s)")
    ap.add_argument("--paths", default="0,1,2,3", help="headless: path keys to cycle")
    args = ap.parse_args()
    config.CAMERA_BACKEND = args.backend

    if args.list_cameras:
        list_cameras()
        return

    preset_dots = None
    # The simulator keeps its own motor cache so fake motor numbers never reach real hardware.
    ff_file = os.path.join(HERE, "motor_ff_sim.json" if args.sim else "motor_ff.json")
    if args.sim:
        from sim import FakeSerial, SimCamera, World
        world = World()
        cam = SimCamera(world)
        gimbal = GimbalLink(ser=FakeSerial(world))
        preset_dots = cam.dots_px if args.headless else None
    else:
        if not args.port:
            ap.error("--port is required (or use --sim)")
        print(f"Opening camera {args.camera}...")
        cam = ThreadedCamera(args.camera)
        print(f"Opening {args.port}...")
        gimbal = GimbalLink(args.port)

    ui = UI(args.headless)
    go_home = True
    try:
        print("Waiting for ESP32...")
        if not gimbal.wait_ready():
            raise RuntimeError("ESP32 not responding. Flash env:track and check the port.")
        gimbal.start_log(LOG_DIR, time.strftime("%Y%m%d_%H%M%S"))
        gimbal.configure()
        stage_motors(gimbal, ff_file)
        gimbal.laser(True)
        print("Waiting for camera frames...")
        wait_frame(cam)
        print("Camera OK. Look for the 'laser tracker' window.")

        wall = stage_wall(ui, cam, args.redo_dots, preset_dots)
        while True:
            start = stage_jog(ui, cam, gimbal, wall)
            try:
                mm, lat = stage_calibrate(ui, cam, gimbal, wall, start)
            except RuntimeError as ex:
                print(f"Calibration failed: {ex}")
                if ui.headless:
                    raise
                continue
            if run(ui, cam, gimbal, wall, mm, lat, args) != "recalibrate":
                break
    except KeyboardInterrupt:
        pass
    finally:
        print("Returning to boot pose and shutting down...")
        gimbal.close(go_home=go_home)
        cam.close()
        if not args.headless:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    sys.exit(main())
