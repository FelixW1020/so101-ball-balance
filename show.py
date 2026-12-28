"""Where the ball should be, for `feel.py --show`: the arm rolls it along these ways instead of only holding it in the middle.

Every figure starts and ends in the middle of the paddle, at rest. cm; axis 0 is away from the arm, axis 1 the arm's left.

    $PY show.py            draws the ways into show.png, says how fast the ball goes and how much tilt that takes
"""
from __future__ import annotations

import sys

import numpy as np

REST = 2.0                                                                  # s in the middle between two figures


def soft(u):
    """0 -> 1 without a jerk at either end"""
    u = np.clip(u, 0, 1); return u ** 3 * (10 - 15 * u + 6 * u * u)


def circle(t, r=2.8, lap=4.0, laps=3, turn=1):
    """round and round: spirals out during the first lap's half, and back in at the end"""
    T = lap * laps; a = turn * 2 * np.pi * t / lap; e = r * soft(t / (lap / 2)) * soft((T - t) / (lap / 2)); return np.stack([e * np.cos(a), e * np.sin(a)], -1)


def eight(t, side=3.2, out=1.9, lap=5.0, laps=2):
    """a lying eight"""
    T = lap * laps; a = 2 * np.pi * t / lap; e = soft(t / 1.2) * soft((T - t) / 1.2); return np.stack([out * e * np.sin(2 * a), side * e * np.sin(a)], -1)


def corners(t, d=2.3, go=1.3, stay=.9):
    """four corners, a stop at each"""
    P = np.array([(0, 0), (d, d), (d, -d), (-d, -d), (-d, d), (0, 0)], float); t = np.asarray(t, float); out = np.zeros(t.shape + (2,)) + P[0]
    for i in range(1, len(P)):
        out = out + (P[i] - P[i - 1]) * soft((t - (i - 1) * (go + stay)) / go)[..., None]
    return out


FIGURES = {"circle": (circle, 12.0), "eight": (eight, 10.0), "corners": (corners, 5 * 2.2), "back": (lambda t: circle(t, turn=-1), 12.0)}        # back: the circle the other way round


class Show:
    """figures one after the other, for ever"""

    def __init__(self, names=("circle", "eight", "corners", "back"), size=1.0):
        self.names, self.size = tuple(names), size; self.long = sum(FIGURES[n][1] + REST for n in self.names)

    def at(self, t):
        """-> (n, 2) cm"""
        t = np.atleast_1d(np.asarray(t, float)) % self.long; out = np.zeros(t.shape + (2,)); s = 0.0
        for n in self.names:
            f, T = FIGURES[n]; on = (t >= s) & (t < s + T); out[on] = f(t[on] - s); s += T + REST
        return out * self.size

    def name(self, t):
        t = t % self.long; s = 0.0
        for n in self.names:
            if s <= t < s + FIGURES[n][1]:
                return n
            s += FIGURES[n][1] + REST
        return None

    def target(self, t, h=.02):
        """-> place, speed, acceleration, each (2,)"""
        a, b, c = self.at([t - h, t, t + h]) if t > h else np.zeros((3, 2)); return b, (c - a) / (2 * h), (a - 2 * b + c) / h ** 2


if __name__ == "__main__":
    import cv2
    s = Show(); t = np.arange(0, s.long, .01); P = s.at(t); v = np.gradient(P, .01, axis=0); a = np.gradient(v, .01, axis=0); tiles = []
    for n in s.names:
        on = np.array([s.name(x) == n for x in t]); print(f"{n:8s} {FIGURES[n][1]:4.1f} s: out to {np.linalg.norm(P[on], axis=1).max():.1f} cm, up to {np.linalg.norm(v[on], axis=1).max():.1f} cm/s, tilt up to {np.linalg.norm(a[on], axis=1).max() / 10.27:.1f} deg")
        g = np.full((300, 300, 3), 255, np.uint8); cv2.ellipse(g, (150, 150), (int(7.1 * 20), int(6.5 * 20)), 0, 0, 360, (80, 80, 230), 2); q = np.stack([150 - P[on][:, 1] * 20, 150 - P[on][:, 0] * 20], 1).astype(int); cv2.polylines(g, [q], False, (0, 120, 255), 2); cv2.putText(g, n, (8, 20), 0, .6, (0, 0, 0), 1); tiles.append(g)
    cv2.imwrite(sys.argv[1] if len(sys.argv) > 1 else "show.png", cv2.hconcat(tiles)); print("one round of all figures:", round(s.long), "s; biggest jump between two ticks:", np.abs(np.diff(P, axis=0)).max().round(3), "cm")
