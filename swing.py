"""Plans the upward strokes of the paddle by trying them on the wrist model (wrist_model.py): the motor never speeds up quicker than 2232 deg/s2, so a stroke has to be begun with
the right run-up. A stroke is: goal A (paddle down), and from a chosen moment on goal B (paddle up). A few hundred of them are tried at once on a copy of the wrist as it is now;
the one that has the wanted tilt and speed at the hit and does not swing through too far (the paddle has to be back for the next hit) is taken, and made better with every tick. It opens no port and no camera.

    s = Swing(q)                          # q: deg, flex as the encoder shows it
    s.seen(goal, q, dt)                   # every tick: the goal sent last, the encoder now
    s.aim(q1, v1, left, level, goal, new, then)   # the hit: place deg, speed deg/s, s from now. new: another hit than the last time. then: the same three for the hit after it
    s.goal(ago)                           # the goal for now, `ago` s after `aim`
"""
from __future__ import annotations

import math

import numpy as np

import wrist_model as WM

H = .003                                  # s, step of the tries
RND = np.random.default_rng(7)
# a stroke against the place at the hit: goal A deg, moment of the change s before the hit, goal B deg; twice, for two hits
_g = [v.ravel() for v in np.meshgrid((0.0, 1.0, 2.0, 3.2, 4.6, 6.5), (.036, .052, .068, .084, .102, .124), (-1.2, -2.6, -4.2, -6.5), indexing="ij")]
FIRST = np.column_stack([*_g, *(RND.uniform(lo, hi, len(_g[0])) for lo, hi in ((1.0, 6.0), (.045, .10), (-6.0, -2.0)))])
NEAR = np.concatenate([np.zeros((1, 6)), RND.normal(0, 1, (110, 6)), RND.normal(0, .3, (60, 6))]) * (.9, .009, 1.1, 1.2, .012, 1.3)


class Follower:
    """The wrist model run along with the real joint. What the joint does otherwise is put down to its zero, which is another one in every round."""

    def __init__(self, k, q, home, learn=3.0):
        self.j = WM.Joint(**(k | dict(home=home)), at=q); self.learn, self.moved = learn, 0.0

    def seen(self, goal, q, dt):
        j = self.j
        for _ in range(max(1, min(40, round(dt / j.dt)))):
            j.step(goal)
        off = q - j.angle; self.moved = max(self.moved - dt, 0.0) if abs(j.v) < 3 else .05
        if self.moved or abs(off) > .4:
            j.home = min(max(j.home + self.learn * off * dt / j.lag * .1, -3.0), 3.0)
        j.q += .25 * off


class Swing:
    def __init__(self, q, home=-.4, step=2.0, room=8.0, brake=.02, sharp=.1, second=.5, effort=.01):
        """brake: how much a swing beyond the hit costs. sharp: how much it matters that the speed is right 9 ms early or late, too. second: weight of the hit after the next"""
        self.brake, self.sharp, self.second, self.effort = brake, sharp, second, effort; self.f = Follower(WM.FLEX, q, home); self.step, self.room, self.best, self.cost, self.left = step, room, None, 0.0, 0.0

    def seen(self, goal, q, dt):
        self.f.seen(goal, q, dt)

    def tries(self, P, T, T2, goal):
        """each row of P: goal A until S s before the hit in T s, then B; the same for the hit T2 s later -> flex, its speed, where the motor's own path would stop: 9 ms before, at and 9 ms after the hit, and at the second hit"""
        A, S, B, A2, S2, B2 = P.T; j = self.f.j; n = len(A); pl, w, q, v, a, va, sl = (np.full(n, float(x)) for x in (j.plan, j.fast, j.q, j.v, j.a, j.va, j.slid)); g = np.full(n, float(goal)); old = g; f, z, share, extra, slip = j.arm
        m, cap, lag, rub, home = j.cap * H, j.cap, j.lag, j.rub, j.home; marks = [max(int(round(x / H)), 1) for x in (T - .009, T, T + .009, T + T2)]; per = self.step * H / .01; out = {}
        for i in range(1, (marks[3] if self.second else marks[2]) + 1):
            t = i * H; to = np.where(T - t > S, A, B) if t < T + .005 else np.where(T + T2 - t > S2, A2, B2); g = g + np.clip(to - g, -per, per); wait, old = old, g; d = wait - pl; aw, ad = np.abs(w), np.abs(d)
            w = np.where((d * w < 0) | (aw * aw >= 2 * cap * ad), np.where(aw <= m, 0.0, w - np.copysign(m, w)), w + np.copysign(np.minimum(m, ad / H), d)); pl = pl + w * H
            pull = pl - q + home; ap = np.abs(pull); nv = np.where(ap <= rub, 0.0, (pull - np.copysign(rub, pull)) / lag); jerk = (nv - v) / H; v = nv; q = q + v * H
            va = va + H * (-f * f * (a + extra * (a - sl)) - 2 * z * f * va - share * jerk); a = a + H * va; sl = np.clip(sl, a - slip, a + slip)
            if i in marks:
                out[i] = q + a, v + va, pl + w * np.abs(w) / 2 / cap
        return [out.get(i) for i in marks]

    def aim(self, q1, v1, left, level, goal, new, then):
        q2, v2, T2 = then; at = np.array([q1, 0, q1, q2, 0, q2])
        if new or self.best is None:
            P = FIRST + at
            if self.best is not None:                          # the second stroke of the last plan is the first of this one
                P = np.concatenate([P, np.concatenate([self.best[3:], [q2 + 3.0, .07, q2 - 4.0]]) + NEAR])
        else:
            P = self.best + NEAR
        for c in (0, 2, 3, 5):
            P[:, c] = np.clip(P[:, c], level - self.room, level + self.room)
        for c in (1, 4):
            P[:, c] = np.clip(P[:, c], .012, .2)
        (_, va, _), (q, v, far), (_, vb, _), two = self.tries(P, left, T2, goal)
        c = ((q - q1) / .6) ** 2 + ((v - v1) / 5) ** 2 + self.sharp * (((va - v1) / 6) ** 2 + ((vb - v1) / 6) ** 2) + self.brake * (far - q1) ** 2 + self.effort * ((P[:, 0] - q1) ** 2 + (P[:, 2] - q1) ** 2)
        if self.second:
            c += self.second * (((two[0] - q2) / .6) ** 2 + ((two[1] - v2) / 5) ** 2 + self.brake * (two[2] - q2) ** 2) + .3 * self.effort * ((P[:, 3] - q2) ** 2 + (P[:, 5] - q2) ** 2)
        i = int(c.argmin()); self.best, self.cost, self.left, self.gets = P[i].copy(), float(c[i]), left, (float(q[i]), float(v[i]))

    def goal(self, ago=0.0):
        A, S, B = self.best[:3]; return float(A if self.left - ago - H > S else B)
