"""Camera capture (Camo shows up as a normal webcam) and laser-spot detection."""

import sys
import threading
import time

import cv2
import numpy as np

import config


def _backend():
    if sys.platform.startswith("win"):
        return {"msmf": cv2.CAP_MSMF, "dshow": cv2.CAP_DSHOW}.get(config.CAMERA_BACKEND, cv2.CAP_ANY)
    if sys.platform == "darwin":
        return cv2.CAP_AVFOUNDATION
    return cv2.CAP_ANY


def list_cameras(max_index=4):
    """Print which camera indices give a real picture (brightness ~0 = black frames)."""
    for i in range(max_index):
        cap = cv2.VideoCapture(i, _backend())
        if cap.isOpened():
            frame = None
            for _ in range(15):          # some virtual cams need a few frames to warm up
                ok, f = cap.read()
                frame = f if ok else frame
            if frame is not None:
                print(f"  camera {i}: {frame.shape}  brightness {frame.mean():.0f}")
            else:
                print(f"  camera {i}: opened, no frames")
        else:
            print(f"  camera {i}: -")
        cap.release()


class ThreadedCamera:
    """Always holds the newest frame. OpenCV's internal buffer otherwise adds
    several frames of latency, which hurts a feedback loop."""

    def __init__(self, index=config.CAMERA_INDEX, width=config.FRAME_W, height=config.FRAME_H):
        self.cap = cv2.VideoCapture(index, _backend())
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open camera {index}. Run with --list-cameras.")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self._lock = threading.Lock()
        self._frame = None
        self._t = 0.0
        self._seq = 0
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self):
        prev = None
        while self._running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.005)
                continue
            # A stalled stream (Camo hiccup) repeats the exact same image. Real frames always
            # differ a little (sensor noise), so drop exact repeats: a frozen feed then looks
            # like "no new frame" instead of a stale picture with a fresh timestamp.
            small = frame[::16, ::16].copy()
            if prev is not None and np.array_equal(small, prev):
                continue
            prev = small
            t = time.monotonic()
            with self._lock:
                self._frame, self._t = frame, t
                self._seq += 1

    def read(self):
        """Returns (frame, timestamp, seq). frame is None until the first one arrives."""
        with self._lock:
            return self._frame, self._t, self._seq

    def close(self):
        self._running = False
        self._thread.join(timeout=1.0)
        self.cap.release()


def laser_score(frame):
    f = frame.astype(np.int16)
    b, g, r = f[:, :, 0], f[:, :, 1], f[:, :, 2]
    redness = r - ((g + b) >> 1)
    brightness = np.maximum(np.maximum(r, g), b)
    score = 0.6 * redness + 0.4 * brightness
    return cv2.GaussianBlur(score.astype(np.float32), (5, 5), 0)


def detect_laser(frame, roi_mask=None, min_score=config.LASER_MIN_SCORE):
    """Returns ((x, y) sub-pixel centroid, peak score) or (None, peak score)."""
    score = laser_score(frame)
    if roi_mask is not None:
        score = np.where(roi_mask, score, 0.0).astype(np.float32)

    _, peak, _, peak_loc = cv2.minMaxLoc(score)
    if peak < min_score:
        return None, peak

    mask = (score >= 0.6 * peak).astype(np.uint8)
    n, labels, stats, cents = cv2.connectedComponentsWithStats(mask, connectivity=8)
    lbl = labels[peak_loc[1], peak_loc[0]]
    if lbl == 0 or stats[lbl, cv2.CC_STAT_AREA] > config.LASER_MAX_AREA_PX:
        return None, peak

    # Score-weighted centroid of the blob containing the peak.
    x0, y0 = stats[lbl, cv2.CC_STAT_LEFT], stats[lbl, cv2.CC_STAT_TOP]
    w, h = stats[lbl, cv2.CC_STAT_WIDTH], stats[lbl, cv2.CC_STAT_HEIGHT]
    sub = score[y0:y0 + h, x0:x0 + w] * (labels[y0:y0 + h, x0:x0 + w] == lbl)
    total = sub.sum()
    if total <= 0:
        return (float(cents[lbl][0]), float(cents[lbl][1])), peak
    ys, xs = np.mgrid[y0:y0 + h, x0:x0 + w]
    return (float((xs * sub).sum() / total), float((ys * sub).sum() / total)), peak


def mask_view(frame, roi_mask=None):
    """Debug view of the detector's score, to tune exposure and LASER_MIN_SCORE."""
    score = laser_score(frame)
    if roi_mask is not None:
        score = np.where(roi_mask, score, 0.0)
    vis = np.clip(score, 0, 255).astype(np.uint8)
    vis = cv2.applyColorMap(vis, cv2.COLORMAP_INFERNO)
    return vis


def detect_laser_near(frame, center_px, radius, min_contrast=config.LASER_MIN_CONTRAST):
    """Find the laser only inside a square window around where we expect it, judged
    against the local background (peak minus median score in the window). Bright
    windows / lamps elsewhere in the frame can't win. Returns ((x, y), contrast) or (None, contrast)."""
    h, w = frame.shape[:2]
    cx, cy = int(center_px[0]), int(center_px[1])
    x0, x1 = max(cx - radius, 0), min(cx + radius, w)
    y0, y1 = max(cy - radius, 0), min(cy + radius, h)
    if x1 - x0 < 8 or y1 - y0 < 8:
        return None, 0.0
    crop = frame[y0:y1, x0:x1]
    score = laser_score(crop)
    base = float(np.median(score))
    px, peak = detect_laser(crop, min_score=base + min_contrast)
    if px is None:
        return None, peak - base
    return (px[0] + x0, px[1] + y0), peak - base
