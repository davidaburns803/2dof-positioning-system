"""Paths in wall coordinates. (0,0) = top-left dot, (1,1) = bottom-right dot.

Each path maps a phase s in [0, 1) to a point (u, v). Add your own by writing a
function and adding it to PATHS.
"""

import math

import numpy as np

import config

C = 0.5  # center of the dot rectangle


def _polyline(pts, s):
    """Constant-speed walk around a closed polygon."""
    pts = np.asarray(pts + [pts[0]], dtype=float)
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    d = (s % 1.0) * seg.sum()
    for i, L in enumerate(seg):
        if d <= L:
            return pts[i] + (pts[i + 1] - pts[i]) * (d / L)
        d -= L
    return pts[-1]


def center(s, r):
    return np.array([C, C])


def square(s, r):
    return _polyline([[C - r, C - r], [C + r, C - r], [C + r, C + r], [C - r, C + r]], s)


def circle(s, r):
    a = 2 * math.pi * s
    return np.array([C + r * math.cos(a), C + r * math.sin(a)])


def figure8(s, r):
    a = 2 * math.pi * s
    return np.array([C + r * math.sin(a), C + r * math.sin(a) * math.cos(a)])


def triangle(s, r):
    pts = [[C + r * math.cos(math.radians(-90 + 120 * k)),
            C + r * math.sin(math.radians(-90 + 120 * k))] for k in range(3)]
    return _polyline(pts, s)


def star(s, r):
    pts = [[C + r * math.cos(math.radians(-90 + 144 * k)),
            C + r * math.sin(math.radians(-90 + 144 * k))] for k in range(5)]
    return _polyline(pts, s)


def lissajous(s, r):
    a = 2 * math.pi * s
    return np.array([C + r * math.sin(3 * a), C + r * math.sin(2 * a)])


# key -> (name, function)
PATHS = {
    ord("0"): ("center", center),
    ord("1"): ("square", square),
    ord("2"): ("circle", circle),
    ord("3"): ("figure-8", figure8),
    ord("4"): ("triangle", triangle),
    ord("5"): ("star", star),
    ord("6"): ("lissajous", lissajous),
}


class PathRunner:
    def __init__(self, fn=circle, name="circle"):
        self.set(fn, name)
        self.period = config.PATH_PERIOD_S
        self.scale = config.PATH_SCALE
        self.paused = False
        self._phase = 0.0
        self._last = None
        self.fixed_point = None  # set by mouse click

    def set(self, fn, name):
        self.fn, self.name = fn, name
        self.fixed_point = None
        self._phase = 0.0

    def point_at_phase(self, phase):
        if self.fixed_point is not None:
            return np.array(self.fixed_point)
        return self.fn(phase % 1.0, self.scale)

    def step(self, now):
        """Advance phase by elapsed time; returns current desired point."""
        if self._last is not None and not self.paused:
            self._phase += (now - self._last) / self.period
        self._last = now
        return self.point_at_phase(self._phase)

    @property
    def is_static(self):
        return self.fixed_point is not None or self.paused or self.fn is center

    @property
    def current(self):
        return self.point_at_phase(self._phase)

    def point_ago(self, seconds):
        """Where the path was `seconds` ago (for comparing against delayed camera frames)."""
        back = 0.0 if self.paused else seconds / self.period
        return self.point_at_phase(self._phase - back)

    def polyline(self, n=240):
        if self.fixed_point is not None:
            return np.array([self.fixed_point])
        return np.array([self.fn(i / n, self.scale) for i in range(n + 1)])
