"""Serial link to the ESP32 inner loop (src/track.cpp).

Everything is recorded: every setpoint sent (tx log) and every 100 Hz telemetry row
(rx log: encoder angle, goal, slewed command, command velocity, PWM, settled, saturation).
"""

import bisect
import collections
import csv
import os
import threading
import time

import numpy as np

import config

Telemetry = collections.namedtuple(
    "Telemetry",
    "yaw tilt goal_yaw goal_tilt cmd_yaw cmd_tilt v_yaw v_tilt pwm_yaw pwm_tilt settled sat t")


class GimbalLink:
    def __init__(self, port=None, baud=config.BAUD, ser=None):
        if ser is None:
            import serial  # lazy so --sim works without pyserial

            # Opening the port resets most ESP32 boards (DTR) -> encoders re-zero.
            ser = serial.Serial(port, baud, timeout=0.05)
        self.ser = ser
        self._wlock = threading.Lock()
        self._slock = threading.Lock()
        self._hist = collections.deque(maxlen=1000)   # (t, yaw, tilt)
        self.state = None
        self.ready = False
        # Backlash play model. The encoder sits on the motor side; the laser sits after the
        # gear slack. "Effective" angle = where the laser side really is, in units of the
        # motor angle when the slack is taken up in the + direction:
        #   eff stays put while the motor moves inside the slack, and is dragged along at
        #   eff = motor (pushing +) or eff = motor + play (pushing -).
        self.play = [0.0, 0.0]
        self._eff = None
        self.k_results = {}
        self._ok = collections.deque(maxlen=50)
        self._target = None
        self._target_t = 0.0
        self.command_fn = None     # fn(now) -> (yaw, tilt); sender calls it every tick
        self.send_rate = 0.0
        self.paused = False        # stop streaming (used during K)
        self._tx_log = self._rx_log = None
        self._log_files = []
        self._running = True
        threading.Thread(target=self._reader, daemon=True).start()
        threading.Thread(target=self._sender, daemon=True).start()

    # ------------------------------------------------------------------ logging
    def start_log(self, directory, stamp):
        os.makedirs(directory, exist_ok=True)
        ftx = open(os.path.join(directory, f"tx_{stamp}.csv"), "w", newline="")
        frx = open(os.path.join(directory, f"rx_{stamp}.csv"), "w", newline="")
        self._log_files = [ftx, frx]
        tx, rx = csv.writer(ftx), csv.writer(frx)
        tx.writerow(["t", "goal_yaw", "goal_tilt", "goal_vyaw", "goal_vtilt"])
        rx.writerow(list(Telemetry._fields))
        self._tx_log, self._rx_log = tx, rx

    def stop_log(self):
        self._tx_log = self._rx_log = None
        for f in self._log_files:
            f.close()
        self._log_files = []

    # ------------------------------------------------------------------ threads
    def _reader(self):
        buf = b""
        while self._running:
            try:
                chunk = self.ser.read(512)
            except Exception:
                time.sleep(0.05)
                continue
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self._handle(line.decode(errors="ignore").strip())

    def _handle(self, line):
        if not line:
            return
        if line.startswith("P "):
            p = line.split()
            if len(p) != 13:
                return
            try:
                f = [float(x) for x in p[1:9]]
                s = Telemetry(*f, int(p[9]), int(p[10]), p[11] == "1", int(p[12]), time.monotonic())
            except ValueError:
                return
            with self._slock:
                self.state = s
                m = (s.yaw, s.tilt)
                if self._eff is None:
                    self._eff = list(m)
                for i in range(2):
                    self._eff[i] = min(max(self._eff[i], m[i]), m[i] + self.play[i])
                self._hist.append((s.t, self._eff[0], self._eff[1]))
            log = self._rx_log
            if log:
                log.writerow([f"{v:.4f}" if isinstance(v, float) else int(v) for v in s])
            return
        if line.startswith("K "):
            print(f"[esp32] {line}")
            p = line.split()
            try:
                self.k_results[p[1]] = dict(
                    f0p=float(p[2]), kvp=float(p[3]), f0n=float(p[4]), kvn=float(p[5]),
                    vmaxp=float(p[6]), vmaxn=float(p[7]), ok=p[8] == "1",
                    reason=p[9] if len(p) > 9 else "?")
            except (ValueError, IndexError):
                pass
            return
        if line.startswith("READY"):
            self.ready = True
        if line.startswith("OK"):
            self._ok.append(line)
            return
        print(f"[esp32] {line}")

    def _sender(self):
        period = 1.0 / config.SEND_HZ
        next_t = time.perf_counter()
        n, t_rate = 0, time.perf_counter()
        while self._running:
            if not self.paused:
                fn = self.command_fn
                vel = (0.0, 0.0)
                if fn is not None:
                    try:
                        y, p, vy, vp = fn(time.monotonic())
                        self._target = self._clamp(y, p)
                        vel = (vy, vp)
                    except Exception as ex:
                        print(f"[gimbal] command_fn error: {ex}")
                tgt = self._target
                if tgt is not None:
                    self._write(f"T {tgt[0]:.3f} {tgt[1]:.3f} {vel[0]:.3f} {vel[1]:.3f}")
                    log = self._tx_log
                    if log:
                        log.writerow([f"{time.monotonic():.4f}", f"{tgt[0]:.4f}", f"{tgt[1]:.4f}",
                                      f"{vel[0]:.4f}", f"{vel[1]:.4f}"])
                    n += 1
            now = time.perf_counter()
            if now - t_rate >= 1.0:
                self.send_rate, n, t_rate = n / (now - t_rate), 0, now
            next_t += period
            delay = next_t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.perf_counter()

    def _write(self, s):
        with self._wlock:
            self.ser.write((s + "\n").encode())

    @staticmethod
    def _clamp(yaw, tilt):
        return (min(max(float(yaw), config.YAW_LIMITS[0]), config.YAW_LIMITS[1]),
                min(max(float(tilt), config.TILT_LIMITS[0]), config.TILT_LIMITS[1]))

    # ------------------------------------------------------------------ API
    def wait_ready(self, timeout=8.0):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self.ready and self.state is not None:
                return True
            self._write("?")
            time.sleep(0.4)
        return False

    def configure(self, vmax=None):
        self._write("W 500")
        self._write("G Y %.4f %.4f %d %d %d %d" % config.YAW_GAINS)
        self._write("G P %.4f %.4f %d %d %d %d" % config.TILT_GAINS)
        self.set_slew(vmax or config.SLEW_VMAX)

    def set_slew(self, vmax):
        self.inner_vmax = vmax
        self._write(f"R {vmax:.2f} {config.SLEW_ACCEL:.2f}")

    def send_ff(self, axis, r):
        self._write(f"F {axis} {r['f0p']:.3f} {r['kvp']:.6f} {r['f0n']:.3f} {r['kvn']:.6f}")

    def characterize(self, timeout=20.0):
        """Run K on the ESP32. Blocks ~5 s; the gimbal moves each axis out and back."""
        self.paused = True
        self.command_fn = None
        self._target = None
        self.k_results = {}
        self._ok.clear()
        time.sleep(0.05)
        self._write("K")
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if any(x.startswith("OK K") for x in self._ok):
                break
            time.sleep(0.05)
        self.paused = False
        return dict(self.k_results)

    def set_target(self, yaw, tilt):
        self.command_fn = None
        self._target = self._clamp(yaw, tilt)
        self._target_t = time.monotonic()
        self._write(f"T {self._target[0]:.3f} {self._target[1]:.3f}")

    @property
    def target(self):
        return self._target

    def laser(self, on):
        self._write(f"L {1 if on else 0}")

    def hold(self):
        self.command_fn = None
        self._target = None
        self._write("H")

    def get_state(self):
        with self._slock:
            return self.state

    def effective_now(self):
        """Laser-side angles (backlash-corrected), deg. Use these with the motor map."""
        with self._slock:
            return None if self._eff is None else np.array(self._eff)

    def set_play(self, play):
        """Set measured backlash (deg per axis). Call right after approaching the current
        pose in the + direction on both axes, so the slack is known to be on the + side."""
        with self._slock:
            self.play = [float(play[0]), float(play[1])]
            if self.state is not None:
                self._eff = [self.state.yaw, self.state.tilt]
        # the ESP32 compensates commands at 100 Hz and crosses the slack quickly on reversal
        self._write(f"X {self.play[0]:.3f} {self.play[1]:.3f} {config.BL_TAKEUP_DPS:.1f}")

    def angles_at(self, t):
        """Laser-side (backlash-corrected) angles interpolated at time t, for latency alignment."""
        with self._slock:
            hist = list(self._hist)
        if not hist:
            return None
        times = [h[0] for h in hist]
        i = bisect.bisect_left(times, t)
        if i <= 0:
            return hist[0][1], hist[0][2]
        if i >= len(hist):
            return hist[-1][1], hist[-1][2]
        (t0, y0, p0), (t1, y1, p1) = hist[i - 1], hist[i]
        a = (t - t0) / max(t1 - t0, 1e-6)
        return y0 + a * (y1 - y0), p0 + a * (p1 - p0)

    def wait_settled(self, timeout=config.SETTLE_TIMEOUT_S):
        """Block until the ESP32 reports its command at the goal and both axes parked."""
        tgt, t_sent = self._target, self._target_t
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            s = self.get_state()
            if (s and tgt and s.t > t_sent + 0.03 and s.settled
                    and abs(s.goal_yaw - tgt[0]) < 0.01 and abs(s.goal_tilt - tgt[1]) < 0.01):
                return True
            time.sleep(0.01)
        return False

    def close(self, go_home=True):
        try:
            if go_home:
                self.set_target(0.0, 0.0)   # boot pose, so the next power-up zero matches
                self.wait_settled(timeout=10.0)
            self.hold()
            self.laser(False)
            time.sleep(0.1)
        finally:
            self._running = False
            self.stop_log()
            self.ser.close()
