"""Bounces a ping-pong ball on the paddle: decides 100 times a second where wrist flex and wrist roll should go. One arm, plain floats.
The same class runs on the real arm and on the pretend one (try_bounce.py). It opens no camera and no serial port.

    b = Bouncer(pad, lean, height=6.0)
    goal = b.tick(t, tilt, pic)         # t: s. tilt: (flex, roll) deg from the encoders, 0 = fingers level, + = far edge down / arm's left edge down
                                        # pic: None or (time the picture reached the computer, u, v, radius px). goal: (flex, roll) deg
It learns while it plays: the lean, the bounciness, how late the camera is, and by how much the strokes fall short.
Units: cm, s, deg; angles inside the ball's estimate in rad. x: away from the arm, y: the arm's left, z: up from the paddle's middle when level.

How it works
 estimate  where the ball was at the last picture (place, speed, spin, the paddle's lean, bounciness), carried on to now. Hits on the way are worked
           out with the paddle where the encoders say it was. So a picture that is 46 ms old is used for the moment it was taken.
 predict   when and where the ball meets the paddle next.
 plan      one smooth stroke per hit: at that moment the paddle has the tilt that sends the ball back towards the middle, and the upward speed that
           gives the wanted height. The wrist turns about an axis 22 cm behind the paddle's middle, so lifting tilts it too: level only at the hit.
 push      the joints are springs with friction: the goal runs ahead of the stroke by what they lag.
Phases: wait -> join (a dropped ball was seen falling; the first hits with a still paddle, until a picture proves that it flew up again) -> bounce -> settle (no more strokes; `why` says why; `over` once it is level) -> wait again when asked (`again`)
"""
from __future__ import annotations

import math
from collections import deque
from functools import lru_cache

import numpy as np

G, D = 981.0, math.pi / 180
BALL, W, H = 2.0, 640, 360              # cm, px: as in see.py
FLEX = (21.0, .62, .62, -1.1)           # rad/s, damping, friction deg, hangs deg: small moves on the real arm, 27 Dec 2026
ROLL = (28.0, .85, .51, .8)
FAR, HIGH, LOW, BLIND = 6.5, 12.0, 1.5, .25              # it gives up when: next hit this far from the middle, ball this high, hits lower than this (cm), ball unseen (s)
ROOM, STEP, FASTEST = 8.0, 2.0, 40.0    # deg from the believed level, deg a tick, cm/s of the paddle's middle: never more


@lru_cache(None)
def gains(T, v, e, a, cost):
    """How to tilt at a hit (rad) for the ball's place, speed and spin just before it, so that the next hits come back to the middle with little tilt."""
    S = np.array([[1, 0, 0], [0, 1 - a, a], [0, 1.5 * a, 1 - 1.5 * a]]); k = np.array([0, (1 + e - a) * v, 1.5 * a * v]); F = np.array([[1, T, 0], [0, 1, 0], [0, 0, 1.0]])
    A, B = F @ S, F @ k; Q = np.diag([1.0, 0, 0]); R = cost / D ** 2 * .01; P = Q.copy()
    for _ in range(80):
        K = (B @ P @ A) / (R + B @ P @ B); P = Q + A.T @ P @ (A - np.outer(B, K))
    return [float(k) for k in K]


def stroke(q0, v0, a0, q1, v1, a1, T):
    """The smooth way (5th order) from one place, speed and acceleration to another in T s"""
    h = q1 - q0 - v0 * T - a0 * T * T / 2; v = v1 - v0 - a0 * T; a = a1 - a0
    return q0, v0, a0 / 2, (10 * h - 4 * v * T + a * T * T / 2) / T ** 3, (-15 * h + 7 * v * T - a * T * T) / T ** 4, (6 * h - 3 * v * T + a * T * T / 2) / T ** 5


def along(c, t):
    return (c[0] + t * (c[1] + t * (c[2] + t * (c[3] + t * (c[4] + t * c[5])))), c[1] + t * (2 * c[2] + t * (3 * c[3] + t * (4 * c[4] + t * 5 * c[5]))),
            2 * c[2] + t * (6 * c[3] + t * (12 * c[4] + t * 20 * c[5])))


class Wrist:
    """How quick is the flex joint today, and how much does it rub? 18 pretend joints get the same goals as the real one; those that follow it best are believed."""

    def __init__(self, joint, q):
        a, b = np.meshgrid((.55, .65, .75, .87, 1.0, 1.15), (.8, 1.2, 1.7), indexing="ij"); self.a, self.b = a.ravel(), b.ravel(); w, self.z, rub, _ = joint; self.w, self.rub = w * self.a, rub * self.b
        self.q, self.v, self.mean, self.miss = np.full(18, float(q)), np.zeros(18), np.zeros(18), .02 * ((self.a - 1) ** 2 + .1 * (self.b - 1) ** 2); self.weight = 0.0; self.scale = 1.0, 1.0

    def follow(self, goal, q, dt, moving):
        n = max(1, min(6, round(dt / .005)))
        for _ in range(n):
            h = dt / n; pull = goal - self.q; sign = np.where(self.v != 0, np.sign(self.v), np.sign(pull)); v = self.v + h * (self.w ** 2 * (pull - self.rub * sign) - 2 * self.z * self.w * self.v); stick = (np.abs(pull) < self.rub * 1.3) & ((self.v == 0) | (v * self.v < 0)); self.v = np.where(stick, 0.0, v); self.q = self.q + self.v * h
        off = q - self.q; self.mean += (off - self.mean) * dt / .4
        if moving:
            self.miss += ((off - self.mean) ** 2 - self.miss * .7) * dt; self.weight += dt
            if self.weight > .15:
                w = np.exp(-(self.miss - self.miss.min()) / (.15 * self.miss.min() + 1e-4)); w /= w.sum(); self.scale = float(w @ self.a), float(w @ self.b)


class Bouncer:
    def __init__(self, pad, lean, height=6.0, e0=.80, cam_delay=.046, margin=.012, tilt_only=False, strokes=None, still=1, lean_sd=1.5, soft=1.0, max_tilt=5.0,
                 grip=.55, dome=.0, reach=22.0, flex=FLEX, roll=ROLL, ease=-300.0, lead=.012, quick=True, firm=.8, teach=0.0, late=.001, blur=3.0, pull=99.0, part=.3, learn=2.0, freeze=.035, trust=False, room=6.0, servo=False, plan=None, grow=9.0, dull=0.0, early=0, sway=None, start="still", sight=None):
        """pad: see.Paddle. lean: (forward, left) deg of the paddle against level fingers. room: deg the learned lean may move away from it. dull: the paddle gives back less of a faster ball: bounciness = e0 - dull * (speed - 100 cm/s). grow: a stroke has at most this many times the speed that keeps the ball at its present height: low hops leave the wrist too little time for more. sway: the hand's sway that no encoder sees (wrist_model.Hand). servo="rhythm": hand, wrist and ball planned together every tick (rhythm.py); start: "still" the paddle waits still, "swing" or "beat" it swings already when the ball comes. servo: plan the strokes on the wrist model (swing.py), which knows how quickly the motor can speed up. strokes: how many active hits, then settle (None: go on).
        still: first hits with a still paddle, tilt only.
        margin: s added to the camera's delay: on the pretend arm a camera 15 ms later than believed costs a fifth of the balls, one 15 ms earlier none. soft: under 1 = gentler strokes and tilts. max_tilt: deg spent on steering. grip: how much of its
        sideways speed the ball swaps with its spin at a hit. ease: cm/s2 of the paddle at the hit; minus = already slowing, which steadies the height."""
        self.f = float(pad.f); self.o = [float(v) for v in pad.o]; self.fw, self.lf = [float(v) for v in pad.fwd], [float(v) for v in pad.left]
        n = np.cross(pad.fwd, pad.left); n = -n if n[1] > 0 else n; self.up = [float(v) for v in n]
        self.height, self.e0, self.delay, self.delay0, self.tilt_only, self.strokes, self.still = height, e0, cam_delay + margin, cam_delay + margin, tilt_only, strokes, still
        self.soft, self.max_tilt, self.a, self.dome, self.reach, self.ease, self.ahead, self.part, self.learn, self.freeze = soft, max_tilt, grip, dome * D, reach, ease, lead, part, learn, freeze
        self.servo, self.swing, self.side, self.aimed, self.early, self.dull, self.grow, self.how = servo, None, None, None, early, dull, grow, plan or {}; self.trust, self.room = trust, room * D; self.quick, self.firm, self.pull, self.teach, self.late, self.blur = quick, firm, pull, teach, late, blur * blur; self.first = [lean[0] * D, lean[1] * D]; self.believed = list(self.first); self.lean_sd = lean_sd * D; self.f0 = -lean[0]           # f0: flex at which z is measured from
        for k, v in (sight or {}).items():
            assert hasattr(type(self), k), k; setattr(self, k, v)
        self.e00 = e0; self.start, self.beat, self.calm, self.landing, self.shift, self.off_beat = start, None, 0.0, None, 0.0, None; self.sway, self.held_by = sway, None; self.joints = (flex, roll); self.sum = [0.0, 0.0] if servo else [-flex[3], -roll[3]]; self.past = deque(maxlen=48); self.refs = deque(maxlen=48); self.K = {(h, k / 10): None for h in range(1, 13) for k in range(5, 11)}; self.short, self.off, self.judge = 0.0, [0.0, 0.0], None      # short: deg/s the strokes lack, off: deg the tilts lack at the hit
        for h, k in list(self.K):
            v = (2 * G * max(h, 1.5)) ** .5; self.K[h, k] = [gains(2 * v / G, v * (1 + (1 - k) / (1 + k) * go), k, grip, .35 / soft) for go in (0, 1)]
        self.phase, self.why, self.t, self.goal, self.ref, self.plan, self.ends = "wait", "", None, None, None, None, 0.0
        self.shots, self.near, self.saw, self.before = deque(maxlen=8), deque(maxlen=12), -9.0, -9.0; self.ball = None; self.done = 0; self.hits = 0; self.active = 0; self.next = None; self.apex = 0.0; self.e = e0; self.since = 0.0; self.lost = 0; self.tops = []

    # -- what the outside may read
    @property
    def lean(self):
        """deg, forward and left, as learned"""
        return self.believed[0] / D, self.believed[1] / D

    def level(self):
        return -self.believed[0] / D, -self.believed[1] / D

    def state(self):
        """for the log and for handing the ball over: `next` = (s, x, y) of the next hit; place and speed now"""
        b = self.now
        return dict(phase=self.phase, why=self.why, hits=self.hits, strokes=self.active, next=self.next, height=self.apex, e=self.e, lean=self.lean, delay=self.delay, short=self.short, wrist=self.wrist.scale, off=tuple(self.off), place=b and (b[0][0], b[1][0], b[2][0]), speed=b and (b[0][1], b[1][1], b[2][1]))
    now, hand = None, False              # hand: set it while a hand is in the picture: then no strokes, tilt only

    @property
    def ready(self):
        """the paddle does what it should when the ball is let go: still, or in full swing"""
        return self.phase == "wait" and self.t is not None and self.t - self.calm > (.5 if self.start == "still" or not self.beat else 1.0 + self.beat.grow)

    def settle(self, why="asked", steer=True):
        """no more strokes. steer: the ball is still under control, so tilt for each hit until it hops less than LOW; otherwise level at once"""
        steer = steer and not self.beat; self.calm = self.t
        if self.phase in ("join", "bounce"):
            self.phase, self.why, self.steer = "settle", why, steer
        elif self.phase == "settle" and not steer:
            self.steer = False
        if not self.steer:
            self.plan = None

    @property
    def over(self):
        """level and finished: the balancing may take the ball, or `again` waits for the next"""
        return self.phase == "settle" and not self.steer
    steer = False
    keep = .75                           # so much of what a ball taught about the lean is kept for the next (never more than `room` from what was measured)
    # what a picture and a hit are worth; `--way` brings better numbers (juggle.WAYS), read from 20 real balls of 28 Dec 2026
    mid, row, wide, rs, hs = 0.0, 0.0, 0.0, 0.0, 0.0      # a falling ball is a streak: so much of the way from the finder's circle to the streak's middle; ms by which each row of the picture is later than the one above; so much of the way to its half width; the ball looks so much larger, heights so much smaller than they are
    rx, ry, rz = None, None, None                            # cm2, how far a picture may be off, lengthwise, sideways, up; None: from `blur`
    qx, qzv, qz0, zoff = .5, .03, 1.5, 0.0                    # how far a hit may be off: deg of tilt, share of the speed, cm/s; cm the ball touches earlier than thought
    work = 1.0                                                # so much of the paddle's tilt works on the ball
    slack, heed, met, wished = 0.0, 0.0, None, None           # deg by which the hand hangs too low (far edge down) when it meets the ball in the middle of a swing, and so much of what every hit shows is taken over (`felt`)
    drop, top = 20.0, 7.5                # cm: --way still: height the ball is let go at (15 to 20); first seen lower than `top`, it falls
    blind = .40                          # s: the swinging paddle knows the ball well enough to go on for a whole hop without seeing it

    def again(self):
        """ready for the next ball; keeps what it learned about the lean"""
        self.phase, self.why, self.ball, self.now, self.next, self.hits, self.active, self.done, self.apex, self.tops = "wait", "", None, None, None, 0, 0, 0, 0.0, []; self.shots.clear(); self.plan = self.judge = self.aimed = self.landing = self.off_beat = None; self.e0 = min(max(self.e, self.e00 - .05), self.e00 + .05) if self.beat else self.e; self.calm = self.t or 0.0; self.near.clear()
        if self.beat:
            self.beat.again(self.keep)
        if self.room < 6 * D:                                 # the lean was measured: what one ball taught is not carried over to the next
            self.believed = [f + self.keep * (v - f) for f, v in zip(self.first, self.believed)] if self.beat else list(self.first)

    # -- the paddle, from the encoders
    def was(self, t):
        """flex, roll deg at time t"""
        p = self.past; i = len(p) - 1
        while i > 0 and p[i][0] > t:
            i -= 1
        if i >= len(p) - 1:
            return p[-1][1], p[-1][2]
        a, b = p[i], p[i + 1]; f = min(max((t - a[0]) / max(b[0] - a[0], 1e-6), 0.0), 1.0); return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2])

    def plate(self, q, x, y, lean):
        """height of the ball's middle when it lies at x, y; the tilts there, rad"""
        f, r = q; P, R = f * D + lean[0] + self.dome * x, r * D + lean[1] + self.dome * y; return self.zoff - self.reach * (f - self.f0) * D - x * P - y * R, P, R

    # -- the ball. A state is [x, y, z, Cx, Cy, Cz, time]; x = [place, speed, spin, lean], z = [place, speed, bounciness, camera later than thought (s)], C: how sure (only along pictures)
    def fly(self, s, dt):
        x, y, z, X, Y, Z, t = s; x = [x[0] + x[1] * dt, *x[1:]]; y = [y[0] + y[1] * dt, *y[1:]]; z = [z[0] + z[1] * dt - G * dt * dt / 2, z[1] - G * dt, *z[2:]]
        if X is not None:
            F = np.eye(4); F[0, 1] = dt; X, Y = F @ X @ F.T, F @ Y @ F.T; X[3, 3] += (.3 * D) ** 2 * dt; Y[3, 3] += (.3 * D) ** 2 * dt; Z = F @ Z @ F.T
        return [x, y, z, X, Y, Z, t + dt]

    def hit(self, s):
        x, y, z, X, Y, Z, t = s; self.met = t; lean = x[3], y[3]; end = self.past[-1][0]; hi = min(t + .015, end); lo = hi - .03; q = self.was(t); h, P, R = self.plate(q, x[0], y[0], lean)
        w = (self.plate(self.was(hi), x[0], y[0], lean)[0] - self.plate(self.was(lo), x[0], y[0], lean)[0]) / .03; e, a = z[2], self.a; vr = max(w - z[1], 0.0); e = min(max(e - self.dull * (vr - 100), .3), .95); k = self.work * (1 + e - a) * vr; m = self.work * 1.5 * a * vr; new = []
        for v, tilt in ((x, P), (y, R)):                      # v[3] is already in the tilt
            new.append([v[0], (1 - a) * v[1] + a * v[2] + k * tilt, 1.5 * a * v[1] + (1 - 1.5 * a) * v[2] + m * tilt, v[3]])
        if X is not None:
            M = np.array([[1, 0, 0, 0], [k * self.dome, 1 - a, a, k], [m * self.dome, 1.5 * a, 1 - 1.5 * a, m], [0, 0, 0, 1.0]]); q_ = np.diag([0, (k * self.qx * D + .5) ** 2, (m * self.qx * D + 1) ** 2, 0]); X, Y = M @ X @ M.T + q_, M @ Y @ M.T + q_
            M = np.array([[1, 0, 0, 0], [0, -e + self.dull * vr, vr, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]]); Z = M @ Z @ M.T + np.diag([.01, (vr * self.qzv + self.qz0) ** 2, 0, 0])
        return [new[0], new[1], [h, w + e * vr, *z[2:]], X, Y, Z, t]

    def on(self, s, to):
        """the state carried on to time `to`, with the hits on the way -> state, how many, height of the last hop"""
        n, top = 0, 0.0
        while s[6] < to - 1e-9:
            x, y, z = s[:3]; t = s[6]; dt = to - t; tb = None; lean = x[3], y[3]; d0, g0 = 0.0, None
            d = 0.0
            while d < dt:                                     # looks for the moment it meets the paddle, 5 ms at a time
                d1 = min(d + .005, dt); zz = z[0] + z[1] * d1 - G * d1 * d1 / 2
                if zz < 3.0:
                    px, py = x[0] + x[1] * d1, y[0] + y[1] * d1; g1 = zz - self.plate(self.was(t + d1), px, py, lean)[0]
                    if g1 < 0 and (z[1] - G * d1 < 0 or g1 < -.5):
                        g0 = g0 if g0 is not None and d0 == d else max(z[0] + z[1] * d - G * d * d / 2 - self.plate(self.was(t + d), x[0] + x[1] * d, y[0] + y[1] * d, lean)[0], 0.0)
                        tb = d + (d1 - d) * g0 / max(g0 - g1, 1e-6); break
                    d0, g0 = d1, g1
                d = d1
            if tb is None:
                return self.fly(s, dt), n, top
            s = self.hit(self.fly(s, tb)); n += 1; v = max(s[2][1], 0.0); top = v * v / 2 / G
            s = self.fly(s, min(.004, max(to - s[6], 0))) if v > 8 else s
            if v <= 8 or n > 6:                               # it lies on the paddle
                s[2] = [s[2][0], 0.0, *s[2][2:]]; s[6] = to; return s, n, top
        return s, n, top

    def spot(self, u, v, r):
        """picture -> along, left, above the paddle (its own directions)"""
        far = self.f * BALL / max(r * (1 - self.rs), 1e-3); p = (u - W / 2) / self.f * far - self.o[0], (v - H / 2) / self.f * far - self.o[1], far - self.o[2]; return [k * sum(a * b for a, b in zip(p, d)) for d, k in ((self.fw, 1.0), (self.lf, 1.0), (self.up, 1.0 + self.hs))]

    def middle(self, v, r, top=None, low=None, across=None):
        """the finder's circle -> the ball's middle and radius with the streak it draws, and whether the whole streak was seen"""
        if across is None or not (top > 2 and low < 228 and 1.6 * r < across < 2.5 * r and .8 * across < low - top < 2.3 * across):
            return v, r, False
        return v + self.mid * ((top + low) / 2 - v), r + self.wide * (across / 2 - r), True

    cut = 1.0                                                 # so much less a ball counts that the upper edge cuts off: with .6 of it left its size is off by 1.6 %, with .4 by 4 % (whole: .9)

    def look(self, t, u, v, r, top=None, low=None, across=None):
        """-> time taken, place in the room. top, low, across: the streak in the picture (see.streak), if it was measured"""
        share = min(max((v + r) / (2 * r), 0.0), 1.0); self.cut = 1.0 if share > .97 else (1 + 5 * (1 - share) ** 2) ** 2; v, r, _ = self.middle(v, r, top, low, across)
        t += self.row * 1e-3 * (v - 90) - self.delay; f, ro = self.was(t); a, b, h = self.spot(u, v, r); P, R = f * D + self.believed[0], ro * D + self.believed[1]
        return t, a + h * P, b + h * R, h - self.reach * (f - self.f0) * D - a * P - b * R

    def falls(self):
        """Is the ball flying by itself? Three pictures in a row must fit a free fall that has begun -> state or None"""
        p = list(self.shots)[-3:]
        if len(p) < 3 or p[-1][0] - p[0][0] > .12 or max(abs(p[-1][1]), abs(p[-1][2])) > 7:
            return None
        t0 = p[-1][0]; T = np.array([q[0] - t0 for q in p]); A = np.column_stack([np.ones(3), T]); zz = np.array([q[3] for q in p]) + G * T * T / 2; z, vz = np.linalg.lstsq(A, zz, rcond=None)[0]
        bad = np.abs(A @ (z, vz) - zz).max(); still = np.linalg.lstsq(A, zz - G * T * T / 2, rcond=None)[0]; bad2 = np.abs(A @ still - (zz - G * T * T / 2)).max()
        if bad > .5 or not -170 < vz < -58 or bad > bad2 + .15 or z < .3 or z > 14 or p[0][3] - p[-1][3] < 1.8:
            return None
        x = np.linalg.lstsq(A, np.array([q[1] for q in p]), rcond=None)[0]; y = np.linalg.lstsq(A, np.array([q[2] for q in p]), rcond=None)[0]
        x = [float(np.mean([q[1] for q in p])) + .3 * float(x[1]) * -T.mean(), .3 * float(x[1]), 0.0, self.believed[0]]; y = [float(y[0]), .7 * float(y[1]), 0.0, self.believed[1]]; sd = self.lean_sd ** 2
        return [x, y, [float(z), float(vz), self.e0, 0.0], np.diag([.2, 60.0, 25.0, sd]), np.diag([.02, 30.0, 25.0, sd]), np.diag([.1, 60.0, .04 ** 2, self.late ** 2]), t0]

    def comes(self):
        """For the swinging paddle. A ball let go 8 to 11 cm up is above the picture at first, so often only two pictures show it falling before it lands. Two are enough if they fit a ball
        let go at rest 4 to 22 cm up; or three that show it flying up again after its first hit -> state or None, hits so far"""
        p = list(self.shots); sd = self.lean_sd ** 2; f0, r0 = self.was(p[-1][0]); b = p[-1]
        if max(abs(b[1]), abs(b[2])) > 7:
            return None, 0
        def state(q, z, vz, sz, svz):
            T = np.array([k[0] - b[0] for k in q]); A = np.column_stack([np.ones(len(q)), T]); y = np.linalg.lstsq(A, np.array([k[2] for k in q]), rcond=None)[0] if len(q) > 1 else (b[2], 0.0); x = float(np.mean([k[1] for k in q]))
            return [[x, 0.0, 0.0, self.believed[0]], [float(y[0]), .5 * float(y[1]), 0.0, self.believed[1]], [z, vz, self.e0, 0.0], np.diag([.3, 90.0, 25.0, sd]), np.diag([.03, 60.0, 25.0, sd]), np.diag([sz, svz, .04 ** 2, self.late ** 2]), b[0]]
        if len(p) > 1:
            a = p[-2]; dt = b[0] - a[0]
            if .02 < dt < .075:
                m = (b[3] - a[3]) / dt; v = m - G * dt / 2; high = b[3] + v * v / 2 / G - self.plate((f0, r0), b[1], b[2], self.believed)[0]
                if m < -45 and v < -58 and 4 < high < 22 and b[3] > self.plate((f0, r0), b[1], b[2], self.believed)[0] - .4 and math.hypot(b[1] - a[1], b[2] - a[2]) < 2.5:
                    return state([a, b], b[3], v, .1, 130.0), 0
        zero = self.plate((f0, r0), b[1], b[2], self.believed)[0]
        if self.start == "still" and self.drop and 1.0 < b[3] - zero < self.top and b[0] - self.before > .11 and max(abs(b[1]), abs(b[2])) < 4:      # it was not there a picture ago and is well inside the picture now: only a falling ball is that quick, and the height it was let go at says how quick
            return state([b], b[3], -math.sqrt(2 * G * (self.drop - b[3] + zero)), .1, 14.0 ** 2), 0
        q = p[-3:]
        if len(q) == 3 and q[-1][0] - q[0][0] < .12 and len(p) > 3:
            T = np.array([k[0] - b[0] for k in q]); A = np.column_stack([np.ones(3), T]); zz = np.array([k[3] for k in q]) + G * T * T / 2; z, vz = np.linalg.lstsq(A, zz, rcond=None)[0]; bad = np.abs(A @ (z, vz) - zz).max(); fell = any(g[3] - h[3] > 2.0 and h[0] - g[0] < .12 and b[0] - h[0] < .25 for g, h in zip(p[:-3] + q[:1], p[1:-2] + q[:1]))
            if bad < .5 and vz - G * T[0] > 45 and z + max(vz, 0.0) ** 2 / 2 / G > 3 and fell:
                return state(q, float(z), float(vz), .1, 60.0), 1
        return None, 0

    def holds(self):
        """a hand holds the ball: it stays at one height for 6 pictures more than 3.5 cm above the paddle, where a flying ball cannot, or for 12 pictures lower down, where low hops look the same for a while (28 Dec 2026: three good balls were stopped)"""
        def flat(n, least, most):
            h = [v for _, v in list(self.near)[-n:]]; return len(h) == n and self.near[-1][0] - self.near[-n][0] < most and max(h) - min(h) < 1.5 and min(h) > least
        return flat(6, 3.5, .25) or flat(12, -9.0, .5)

    def picture(self, pic):
        t, x, y, z = seen = self.look(*pic); self.before, self.saw = self.saw, t; self.near.append((t, z))
        if self.beat and self.phase in ("join", "bounce") and self.holds():
            return self.settle("a hand holds the ball", False)
        if self.phase == "wait":
            self.shots.append(seen); s, n = self.falls(), 0
            if not s and self.beat:
                s, n = self.comes()
            if s:
                self.ball, self.phase, self.since, self.hits, self.done, self.active, self.lost, self.odd, self.why, self.proof, self.held = s, "join", self.t, n, n, 0, 0, 0.0, "", 0, z
            return
        if self.ball is None or t <= self.ball[6] + 1e-4:
            return
        s, n, top = self.on(self.ball, t); self.done += n
        if n:
            self.felt(self.met)
            self.tops = (self.tops + [top])[-3:]
        X, Y, Z = s[3:6]; off = z - s[2][0]
        if abs(off) > 4 + 25 * Z[0, 0] ** .5 or abs(x - s[0][0]) > 3 + 4 * X[0, 0] ** .5 or abs(y - s[1][0]) > 2.5 + 4 * Y[0, 0] ** .5:      # something else, or the ball is not where it should be
            self.lost += 1; self.ball = s
            return
        if self.done:                                         # a ball still in a hand stops at the paddle; only one that flies is where the bounce puts it, and not where it was
            self.proof += abs(off) < 1.2 and abs(z - self.held) > 1.0
        self.held = z; self.lost = 0; out = []
        for v, C, m, r, late in ((s[0], X, x, self.rx or .12 * self.blur, 0.0), (s[1], Y, y, self.ry or .01 * self.blur, 0.0), (s[2], Z, z, self.rz or .032 * self.blur, -s[2][1])):       # a camera later than thought shows a falling ball too high, a rising one too low
            r *= self.cut; c = C[:, 0] + late * C[:, 3]; k = c / (c[0] + late * c[3] + r); d = m - v[0]; self.odd += .12 * (d * d / (c[0] + late * c[3] + 2 * r) - self.odd); out.append([a + float(g) * d for a, g in zip(v, k)]); C -= np.outer(k, c)
        z_ = out[2]; z_[2] = min(max(z_[2], .55), .95); self.seen = t; new = min(max(self.delay + z_[3], self.delay0 - .03), self.delay0 + .03); self.delay, z_[3] = new, 0.0
        for i in (0, 1):
            out[i][3] = min(max(out[i][3], self.first[i] - self.room), self.first[i] + self.room); self.believed[i] = out[i][3]
        self.e = z_[2]; self.ball = [out[0], out[1], z_, X, Y, Z, t]

    # -- one tick
    def tick(self, t, tilt, pic=None):
        f, r = float(tilt[0]), float(tilt[1]); dt = self.step_ = .01 if self.t is None else max(t - self.t, 1e-3); first = self.t is None; self.t = t
        if self.sway and first:
            import wrist_model; self.held_by = wrist_model.Hand(f, self.sway)
        if self.servo == "rhythm":
            if first:
                import rhythm; self.beat = rhythm.Rhythm(f, reach=self.reach, dull=self.dull, dome=self.dome / D, **self.how)
            else:
                self.beat.seen(f, dt)
        self.past.append((t, self.beat.angle if self.beat else self.held_by.seen(f, dt) if self.sway else f, r))
        if first:
            if self.servo:
                import swing; self.side = swing.Follower(swing.WM.ROLL, r, 0.0)
            if self.servo and not self.beat:
                self.swing = __import__("ahead").Ahead(f, step=STEP, room=ROOM, height=self.height, dull=self.dull, grip=self.a, dome=self.dome, reach=self.reach, **self.how) if self.servo == "ahead" else swing.Swing(f, step=STEP, room=ROOM, **self.how)
            self.wrist, self.sent = Wrist(self.joints[0], f), deque(maxlen=2); self.goal, self.ref, self.began, self.seen = [f, r], [(f, 0.0, 0.0), (r, 0.0, 0.0)], t, t
        elif self.servo:
            self.side.seen(self.goal[1], r, dt)
            if self.swing:
                self.swing.seen(self.goal[0], f, dt)
        if pic is not None:
            self.picture(pic)
        if self.phase in ("join", "bounce") or self.phase == "settle" and self.steer:
            self.follow(t)
        elif self.phase == "settle":
            self.now = self.on([*self.ball[:3], None, None, None, self.ball[6]], t)[0] if self.ball else None
        if self.phase == "wait" or self.over:
            self.rest(t)
            if self.beat:                                     # 1 s level, then it swings until a ball comes
                lv = self.level()[0]; since = t - self.calm - 1.0; self.straight = self.beat.swing(t - self.shift, lv, dt, since) if self.phase == "wait" and self.start != "still" and since > 0 else self.beat.still(lv, dt)
        return self.push(t, dt, f, r)

    def follow(self, t):
        """the ball now, the next hit, and the stroke for it"""
        s, n, top = self.on([*self.ball[:3], None, None, None, self.ball[6]], t); self.now = s; hits = self.done + n; x, y, z = s[:3]; tops = self.tops + [top] * (n > 0)
        if tops:
            self.apex = tops[-1]
        if hits > self.hits:
            self.judge = (self.ends, self.used) if self.used else None
            self.active += sum(1 for k in range(self.hits, hits) if k >= self.still and not self.tilt_only and self.phase == "bounce"); self.hits = hits
            if self.strokes is not None and self.active >= self.strokes:
                self.settle(f"{self.strokes} strokes done")
            if len(tops) > 1 and max(tops[-2:]) < LOW or (self.tilt_only or self.phase == "settle") and tops[-1] < LOW:
                return self.settle(f"hits only {tops[-1]:.1f} cm high", False)
        if t - max(self.seen, self.since) > (self.blind if self.beat else BLIND) + self.delay:
            return self.settle("the ball was not seen", False)
        if self.lost > 3 or self.odd > (4 if self.phase == "join" else 15):
            return self.settle("the ball is not where it should be", False)
        if z[1] > 0 and z[0] + z[1] ** 2 / 2 / G > (17 if self.beat else HIGH):
            return self.settle(f"{z[0] + z[1] ** 2 / 2 / G:.0f} cm high", False)
        if self.phase == "join" and (self.done >= self.still and self.proof or self.trust and hits >= self.still):                                              # a picture has shown the ball after its first hit: it does fly by itself
            self.phase = "bounce"
        lean = x[3], y[3]; want = (2 * G * self.height) ** .5; e, a = z[2], self.a; e0 = e; go = not self.tilt_only and hits >= self.still and self.phase == "bounce" and not self.hand; zh = 0.0
        K = self.K[min(max(round(self.apex if not go and self.apex else self.height), 1), 12), round(e, 1)][go]
        for _ in range(2):
            tau = (z[1] + math.sqrt(max(z[1] ** 2 + 2 * G * (z[0] - zh), 1.0))) / G; vin = G * tau - z[1]; hx, hy = x[0] + x[1] * tau, y[0] + y[1] * tau
            tx, ty = (min(max(-(K[0] * h + K[1] * v[1] + K[2] * v[2]) / D, -self.max_tilt), self.max_tilt) for h, v in ((hx, x), (hy, y)))
            qf, qr = tx - (lean[0] + self.dome * hx) / D, ty - (lean[1] + self.dome * hy) / D; zh = self.plate((qf, qr), hx, hy, lean)[0]
        self.next = (t + tau, hx, hy); self.learned(t)
        for _ in range(3 if self.dull and go else 0):         # the faster it lands, the less it gives back
            e = min(max(e0 - self.dull * (vin + max(self.firm * (want - e * vin) / (1 + e) + (1 - self.firm) * want * (1 - e) / (1 + e), 0.0) - 100), .3), .95)
        if math.hypot(hx, hy) > FAR + 1:
            return self.settle(f"the ball is leaving: next hit {hx:+.1f} forward, {hy:+.1f} left", False)
        if self.beat:
            return self.in_step(t, s, hits, (hx, hy))
        w = min(max(self.firm * (want - e * vin) / (1 + e) + (1 - self.firm) * want * (1 - e) / (1 + e), 1.0), 30.0) * min(self.soft, 1.0) if go else 0.0; acc = self.ease if go else 0.0; w = min(w, self.grow * vin * (1 - e) / (1 + e))
        ta = t + self.ahead; left = t + tau - ta
        if self.servo == "ahead" and not self.tilt_only and self.phase in ("join", "bounce") and hits >= self.still - self.early and not self.hand:       # paddle and ball together, several hits ahead
            if self.aimed is None:
                self.swing.p = None
            self.straight = self.swing.plan((*x[:3], *z[:2], hy, ty * D), lean[0], self.f0, e0, self.step_, False, self.held_by); self.aimed = t, self.hits
        if left > self.freeze:
            up = self.reach * D; k = [self.at(i, ta) for i in (0, 1)]; able = [self.pull * (joint[0] * self.wrist.scale[0]) ** 2 for joint in self.joints]      # deg/s2 the joints can do: no goal beyond what fits into the time left
            qf, qr = (min(max(q, a[0] + a[1] * left / 2 - m * left ** 2 / 5.8), a[0] + a[1] * left / 2 + m * left ** 2 / 5.8) for q, a, m in zip((qf, qr), k, able)); w = min(w, max(able[0] * left / 4 * up, 0.0))
            if self.servo == "ahead":
                pass
            elif self.servo and go:
                new = self.aimed is None or self.aimed[1] != hits; vn = w + e * (vin + w); en = min(max(e0 - self.dull * (vn * 1.12 - 100), .3), .95); wn = min(max(self.firm * (want - en * vn) / (1 + en) + (1 - self.firm) * want * (1 - en) / (1 + en), 1.0), 30.0, self.grow * vn * (1 - en) / (1 + en)); lv = self.level()[0]
                self.swing.aim(qf, -w / up, tau, lv, self.goal[0], new, (lv, -wn / up, min(max(2 * vn / G, .1), .33))); self.aimed = t, hits
            self.plan = [stroke(*k[0], qf + self.off[0], -w / up + self.short * go, -acc / up, left), stroke(*k[1], qr + self.off[1], 0.0, 0.0, left)]; self.ends = t + tau; self.starts = ta; self.used = (self.short * go, *self.off, go)

    def in_step(self, t, s, hits, at):
        """the next three hits, planned together with the hand's swing"""
        x, y, z = s[:3]; lv = self.level(); new = self.aimed is None or self.aimed[1] != hits
        if new and self.landing and hits > 1:
            self.beat.landed(*self.landing)
        zero = self.plate(lv, 0.0, 0.0, (x[3], y[3]))[0]; self.straight, roll, self.landing, left = self.beat.ball((x[0], x[1], y[0], y[1], z[0] - zero, z[1]), 0.0, z[2], lv[0], self.step_, new, self.start == "still" and hits == 0, self.slack)
        self.wished = self.wished if self.wished is not None else deque(maxlen=24); self.wished.append((t, t + left, lv[0] + self.beat.want[0]))
        if self.off_beat is None and hits == 0 and self.start != "still":      # how far from the beat this ball lands: parts of a swing, -.5 to .5
            self.off_beat = ((t + left - self.shift) * self.beat.f + .5) % 1 - .5
        self.next, self.aimed = (t + left, *self.landing), (t, hits); ta = t + self.ahead
        if t + left - ta > self.freeze:
            k = self.at(1, ta); self.plan = [(lv[0], 0.0, 0.0, 0.0, 0.0, 0.0), stroke(*k, lv[1] + roll, 0.0, 0.0, t + left - ta)]; self.ends, self.starts, self.used = t + left, ta, None

    def felt(self, th):
        """after a hit at time th: was the hand at the angle it was sent to? Read from the encoder alone, so no error of the camera gets in. On 28 Dec 2026 it hung .4 and 1.1 deg too low, which pushed every ball forward"""
        w = [q for q in self.wished or () if q[0] < th - .02 and abs(q[1] - th) < .03]
        if w:
            self.missed = self.was(th)[0] - w[-1][2]; self.slack = min(max(self.slack + self.heed * min(max(self.missed, -3.0), 3.0), -2.5), 2.5)
    missed = 0.0

    def learned(self, t):
        """20 ms after a hit: did the paddle do what was wanted at that moment? What it fell short is added to the next strokes"""
        if self.judge and t > self.judge[0] + .02:
            th, (short, *off, go) = self.judge; self.judge = None; m0, m, m1 = (self.was(th + d) for d in (-.015, 0, .015)); r = [x for x in self.refs if abs(x[0] - th) < .03]
            if len(r) > 3:
                T = np.array([x[0] - th for x in r]); (v, q), (_, q2) = (np.polyfit(T, [x[i] for x in r], 1) for i in (1, 2))
                if go:
                    self.short = min(max(self.short + self.teach * (v - short - (m1[0] - m0[0]) / .03), -40.0), 40.0)
                self.off = [min(max(o + self.teach * (w - u - n), -2.0), 2.0) for o, w, u, n in zip(self.off, (q, q2), off, m)]

    def at(self, i, t):
        """the planned place, speed, acceleration of joint i at time t"""
        if self.plan is None:
            q, v, a = self.ref[i]; return q, v, a
        c = self.plan[i]
        if t <= self.ends:
            return along(c, t - self.starts)
        q, v, a = along(c, self.ends - self.starts); d = min(t - self.ends, .05); return q + v * d + a * d * d / 2, (v + a * d) * (t - self.ends < .05), a * (t - self.ends < .05)

    def rest(self, t):
        """level and still. The first way there may be 10 deg: slowly"""
        to = self.level(); ta = t + self.ahead
        if self.plan is None or max(abs(a - b) for a, b in zip(to, self.aim)) > .15 and ta > self.ends:
            k = [self.at(i, ta) for i in (0, 1)]; T = max(.35, max(abs(a[0] - b) for a, b in zip(k, to)) / 12); self.plan = [stroke(*a, b, 0.0, 0.0, T) for a, b in zip(k, to)]; self.starts, self.ends, self.aim, self.used = ta, ta + T, to, None
    aim, used = (0.0, 0.0), None

    def push(self, t, dt, f, r):
        wr = self.wrist; wr.follow(self.sent[0] if len(self.sent) > 1 else f, f, dt, self.phase in ("join", "bounce") and abs(self.ref[0][1]) > 8 or abs(wr.v).max() > 8 and self.phase == "bounce"); out = []; lev = self.level(); most = .7 * FASTEST / self.reach / D; refs = []
        for i, (q, joint) in enumerate(zip((f, r), self.joints)):
            if self.beat and i == 0:
                p = self.beat.p; refs.append((p.rl, p.rv, 0.0)); g = min(max(self.straight, lev[0] - ROOM), lev[0] + ROOM) if abs(q - lev[0]) < ROOM else self.straight; out.append(min(max(g, self.goal[0] - STEP), self.goal[0] + STEP)); continue
            w, z, rub, _ = joint; w, rub = (w * wr.scale[0], rub * (wr.scale[1] if i == 0 else 1)) if self.quick else (w, rub); p, v, a = self.at(i, t + self.ahead); old = self.ref[i][0]
            if self.t - self.began > .02 and abs(p - old) > most * dt:                                      # the plan stays at 70 % of FASTEST: the joint overshoots
                p = old + math.copysign(most * dt, p - old); v = math.copysign(min(abs(v), most), v)
            refs.append((p, v, a)); was = self.refs[-1][i + 1] * .8 + self.refs[-2][i + 1] * .2 if len(self.refs) > 2 else q; err = was - q
            if not self.servo or self.phase == "wait":           # with the wrist model only the waiting paddle is straightened this way: friction holds it up to a degree off
                self.sum[i] = min(max(self.sum[i] + self.learn * err * dt, -3.0), 3.0)
            if self.servo:
                j = (self.side if i else self.swing.f).j; g = p + j.lag * v + j.rub * math.tanh(v / 4) - j.home + self.sum[i]
                if self.servo == "ahead":
                    g = self.straight if i == 0 and self.aimed and self.aimed[0] == t else g
                elif i == 0 and self.aimed and self.phase == "bounce" and self.used and self.used[3] and self.aimed[1] == self.hits:
                    g = self.swing.goal(t - self.aimed[0])
            else:
                g = p + 2 * z / w * v + a / w ** 2 + rub * math.tanh(v / 6) + self.part * err + self.sum[i]
            near = max(ROOM, abs(q - lev[i]))                                                               # on the way to level from further out it may be further out
            g = min(max(g, lev[i] - near), lev[i] + near); g = min(max(g, self.goal[i] - STEP), self.goal[i] + STEP); out.append(g)
        self.ref = refs; self.refs.append((t + self.ahead, refs[0][0], refs[1][0])); self.goal = out; self.sent.append(out[0]); return tuple(out)
