"""Decides how to tilt the paddle. The same code runs in the simulator (many arms at once) and on the real arm (one).

Units: cm, seconds, degrees. Axis 0 is forward (away from the arm), axis 1 is the arm's left.
A positive tilt makes the ball roll the positive way: tilt 0 lowers the far edge, tilt 1 lowers the arm's left edge.

Three parts, called once per tick (100 times a second):
 estimate  camera pictures arrive late. Each one corrects where the ball WAS when it was taken; the joints' own readings since
           then carry that forward to now, and a little further, to when a new tilt takes effect.
 decide    a spring and a damper towards the target, minus the lean the filter has found (table, grip and sag are never level).
 push      the joints stick. The goal sent goes past the wanted tilt by about the friction, and corrects from the encoders.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

TICK = 0.01                                  # s between decisions
ROLL = 0.6 * 981 * np.pi / 180               # cm/s2 per degree of tilt: a hollow ball rolls at 3/5 of g sin(tilt)
HISTORY = 128                                # ticks of joint readings kept (1.28 s)


@dataclass
class Gains:
    spring: float = 2.4                      # rad/s: how fast the ball is pulled to the target
    damp: float = 0.9                        # 1 = no overshoot
    see: float = 14.0                        # rad/s: how fast the filter follows the camera
    lean: float = 1.0                        # rad/s: how fast it learns the lean
    lead: float = 0.05                       # s: how far past "now" it aims, for the motors' lag
    part: float = 0.5                        # share of the joint's error added to its goal
    rest: float = 3.0                        # 1/s: the same, summed over time
    rub: float = 0.25                        # deg: pushed past friction
    cam_delay: float = 0.11                  # s from a picture being taken to its position being known
    max_tilt: float = 10.0                   # deg from level
    max_rate: float = 90.0                   # deg/s of wanted tilt
    max_lean: float = 5.0                    # deg the filter may blame on lean
    max_push: float = 99.0                   # deg of tilt spent on the ball itself, on top of what holds the lean: small = calm
    carry: float = 1e6                       # cm/s: with a hand in the picture, a ball faster than this is being carried: no push against it, nothing learned


TUNED = ("spring", "damp", "see", "lean", "lead", "part", "rest", "rub")


class Balancer:
    """n arms side by side. Every gain may be a number or an array of n."""

    def __init__(self, gains: Gains, n: int = 1, lean=0.0, lag: float = 0.04):
        self.n, self.lag = n, lag
        self.g = {k: np.broadcast_to(np.asarray(v, float), (n,))[:, None] for k, v in vars(gains).items()}
        self.late = np.round(self.g["cam_delay"][:, 0] / TICK).astype(int)
        self.lead = np.round(self.g["lead"][:, 0] / TICK).astype(int)
        self.k = -1                                      # tick number
        self.past = np.zeros((n, HISTORY, 2))            # tilt read from the encoders, by tick
        self.x, self.v = np.zeros((n, 2)), np.zeros((n, 2))
        self.b = np.broadcast_to(np.asarray(lean, float), (n, 2)).copy()       # deg
        self.at = np.zeros(n, int)                       # tick the estimate belongs to
        self.seen = np.full(n, -10 ** 6)                 # tick of the last picture used
        self.want, self.sum = np.zeros((n, 2)), np.zeros((n, 2))
        self.hand = np.zeros(n, bool)                    # is a hand in the picture? The caller says

    # -- estimate
    def _roll(self, x, v, tilt, on):
        a = ROLL * (tilt + self.b) * on
        return x + (v * TICK + a * TICK ** 2 / 2) * on, v + a * TICK

    def picture(self, ball, new, age=0.0):
        """ball (n, 2) cm, in the picture that has just been worked out; new (n,) says for which arms there is one; age: s since
        the picture reached the computer (finding the ball takes time), on top of the camera's own delay."""
        new = np.asarray(new, bool)
        taken = self.k - self.late - int(round(age / TICK))
        first = new & (taken - self.seen > 40)           # nothing for 0.4 s: start again from what is seen
        if first.any():
            self.x[first], self.v[first], self.at[first], self.seen[first] = ball[first], 0, taken[first], taken[first]
        go = new & ~first & (taken > self.seen)
        if not go.any():
            return
        row = np.arange(self.n)
        while (todo := go & (self.at < taken)).any():
            self.x, self.v = self._roll(self.x, self.v, self.past[row, self.at % HISTORY], todo[:, None])
            self.at = self.at + todo
        T = np.where(go, (taken - self.seen) * TICK, 1.0)[:, None]
        p, q = np.exp(-self.g["see"] * T), np.exp(-self.g["lean"] * T)
        off = np.where(go[:, None], np.nan_to_num(ball) - self.x, 0.0)
        self.x = self.x + (1 - p ** 2) * off
        self.v = self.v + (1 - p) ** 2 / T * off
        self.b = np.clip(self.b + (1 - p) ** 2 * (1 - q) / T ** 2 / ROLL * off * self.free(), -self.g["max_lean"], self.g["max_lean"])
        self.seen = np.where(go, taken, self.seen)

    def free(self):
        """(n, 1) 1: the ball may be rolling by itself, 0: a hand carries it (twice `carry` or faster), between: in between"""
        return np.where(self.hand[:, None], np.clip(2 - np.linalg.norm(self.v, axis=1, keepdims=True) / self.g["carry"], 0, 1), 1.0)

    def ahead(self):
        """Where the ball will be when a tilt asked for now takes effect."""
        x, v, at, row = self.x, self.v, self.at.copy(), np.arange(self.n)
        now = self.past[row, self.k % HISTORY]
        end = np.where(self.k - self.late - self.seen > 30, at, self.k + self.lead)      # no ball for 0.3 s: `tick` goes level anyway, and the way from the last picture only gets longer
        while (on := at < end).any():
            later = (at - self.k)[:, None] * TICK
            tilt = np.where(later <= 0, self.past[row, np.minimum(at, self.k) % HISTORY],
                            self.want + (now - self.want) * np.exp(-np.maximum(later, 0) / self.lag))
            x, v = self._roll(x, v, tilt, on[:, None])
            at = at + on
        return x, v

    # -- one tick
    def tick(self, tilt, ball=None, new=None, target=None, age=0.0):
        """tilt (n, 2): deg, read from the encoders now. target: (place, speed, acceleration), each (2,). -> goals for the joints, deg"""
        g = self.g
        self.k += 1
        self.past[:, self.k % HISTORY] = tilt
        if ball is not None:
            self.picture(ball, new, age)
        x0, v0, a0 = target if target is not None else (0.0, 0.0, 0.0)
        x0, v0 = np.asarray(x0) + np.asarray(v0) * g["lead"], np.asarray(v0) + np.asarray(a0) * g["lead"]      # the ball is judged `lead` from now, so the target must be too
        x, v = self.ahead()
        w = (np.asarray(a0) + g["spring"] ** 2 * (x0 - x) + 2 * g["damp"] * g["spring"] * (v0 - v)) / ROLL
        w = w * np.minimum(1, g["max_push"] / np.maximum(np.linalg.norm(w, axis=1, keepdims=True), 1e-9)) * self.free() - self.b
        blind = ((self.k - self.late - self.seen) > 30)[:, None]          # no ball for 0.3 s: level
        w = np.where(blind, -self.b, w)
        size = np.linalg.norm(w, axis=1, keepdims=True)
        w = w * np.minimum(1, g["max_tilt"] / np.maximum(size, 1e-9))
        step = g["max_rate"] * TICK
        self.want = self.want + np.clip(w - self.want, -step, step)
        return self.push(tilt)

    def push(self, tilt):
        g = self.g
        off = self.want - tilt
        self.sum = np.clip(self.sum + g["rest"] * off * TICK, -6, 6)
        return self.want + g["part"] * off + self.sum + g["rub"] * np.tanh(off / 0.15)
