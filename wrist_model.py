"""How the wrist really follows its goals: a pretend wrist fitted to the recorded rounds of 27 Dec 2026. It opens no port and no camera.

    w = Wrist(flex=-8.0, roll=-5.0)             # deg from level, at rest there
    angle, reading = w.step((goal_flex, goal_roll))      # one step = 1 ms. angle: true (flex, roll). reading: what the encoders say (whole encoder steps)
    source ~/so101/config.sh; $PY wrist_model.py [all]   # errors on the recorded rounds, next to the two older models (`all`: the long balancing rounds too, 10 s)

What happens between a goal and the paddle, in this order:
 1 delay    6 ms until the servo uses a new goal.
 2 planner  the servo does not jump to the goal. It moves a point of its own towards it, which speeds up and slows down by at most CAP = 2232 deg/s2 (setting 254) and brakes
            only when the way left asks for it. A goal that turns round while this point is at 60 deg/s: the point goes on for another 27 ms; at 150 deg/s for 67 ms. This is the lateness that a
            fixed delay cannot copy: about 30 ms in smooth strokes, 45 on 5 deg steps, 60 to 80 where a quick movement has to turn round.
            The rounds with the setting `Acceleration` at 0 show the same cap.
 3 lag      the joint's speed is (planned place - place - friction) / lag. Flex 26 ms, roll 54 ms: 1 to 2, as their P gains are 32 and 16.
 4 friction the joint stands still until it is pulled by more than `rub` deg.
 5 arm      flex only. `flex` is the sum of shoulder, elbow and wrist. When the wrist throws the paddle, shoulder and elbow give way and swing back, 3 times a second (`arm`). They
            stand on friction: up to `slip` deg they spring back, beyond that they slide.
 6 home     the goal's zero is found anew in every round (rig.level) and is off by -1.7 to +1.0 deg in flex, -.7 to +.8 in roll. Not a property of the wrist: give it as `home`, or draw one for each pretend round.
"""
from __future__ import annotations

import math
import sys
from collections import deque
from pathlib import Path

CAP, DELAY, STICK, COUNT = 2232.0, .006, 1.1, 360 / 4095          # deg/s2, s, how much more it takes to get going, deg per encoder step
FLEX = dict(lag=.0262, rub=.695, home=-1.475, arm=(14.28, .1006, .2358, 1.063, .469))     # s, deg, deg, (rad/s, damping, share of the wrist's acceleration, extra spring while the arm's friction holds, slip deg)
ROLL = dict(lag=.0543, rub=.457, home=.263, arm=None)
SWAY = (18.85, .10, .8)                                        # rad/s, damping, share of the jerk: flex only, the sway that no encoder sees (class Hand)
HOMES = (-1.7, 1.0), (-.7, .8)                                     # deg: between these it lay in the rounds of 27 Dec 2026


class Joint:
    def __init__(self, lag, rub, home, arm=None, at=0.0, goal=None, dt=.001, cap=CAP, delay=DELAY):
        """at: deg where it stands. goal: the last goal before the first step (default: where it stands)"""
        self.lag, self.rub, self.home, self.arm, self.dt, self.cap = lag, rub, home, arm, dt, cap; goal = at if goal is None else goal
        self.wait = deque([goal] * max(1, round(delay / dt) + 1), maxlen=max(1, round(delay / dt) + 1)); self.plan, self.fast = goal, 0.0        # the planner's point: place and speed
        self.q, self.v = at, 0.0; self.a = self.va = self.slid = 0.0                    # the wrist itself; the arm behind it: how far it has given way, its speed, where its friction holds it

    @property
    def angle(self):
        return self.q + self.a

    @property
    def speed(self):
        return self.v + self.va

    def step(self, goal):
        h = self.dt; self.wait.append(goal); goal = self.wait[0]; d = goal - self.plan; m = self.cap * h; w = self.fast
        if d * w < 0 or w * w / 2 / self.cap >= abs(d):                                 # the goal lies behind, or it is time to brake
            w = 0.0 if abs(w) <= m else w - math.copysign(m, w)
        else:
            w += math.copysign(min(m, abs(d) / h), d)
        if abs(d) < .03 and abs(w) <= m:
            w, self.plan = 0.0, goal
        self.fast = w; self.plan += w * h
        pull = self.plan - self.q + self.home; hold = self.rub * (STICK if self.v == 0 else 1)
        v = 0.0 if abs(pull) <= hold else (pull - math.copysign(self.rub, pull)) / self.lag; jerk = (v - self.v) / h; self.v = v; self.q += v * h
        if self.arm:
            f, z, share, extra, slip = self.arm
            self.va += h * (-f * f * (self.a + extra * (self.a - self.slid)) - 2 * z * f * self.va - share * jerk); self.a += h * self.va; self.slid = min(max(self.slid, self.a - slip), self.a + slip)
        return self.q + self.a


class Hand:
    """What no encoder sees. When the wrist jerks, whatever carries it gives way: the hand with the paddle gets only 1 - share of the jerk at once and the rest through a soft, hardly damped spring.
    hand = q - share (q - p), p = q through that spring. Measured on the room in the wrist camera's film (27 Dec 2026, 23:18), checked on the ball of three other rounds. q: what the encoders say, deg"""

    def __init__(self, q, sway=SWAY):
        self.f, self.z, self.share = sway; self.q = self.p = self.angle = q; self.pv = self.speed = 0.0

    def step(self, q, v, h):
        """h s later the encoders are at q and move at v deg/s"""
        self.pv += h * (self.f * self.f * (q - self.p) + 2 * self.z * self.f * (v - self.pv)); self.p += h * self.pv; self.q = q; self.angle = q - self.share * (q - self.p); self.speed = v - self.share * (v - self.pv); return self.angle

    def seen(self, q, dt):
        """dt s later the encoders say q"""
        a, v, n = self.q, (q - self.q) / dt, max(1, min(100, round(dt / .001)))
        for i in range(n):
            self.step(a + v * dt * (i + 1) / n, v, dt / n)
        return self.angle


class OneSided:
    """The hand behind the wrist as the film of three rounds of 28 Dec 2026 shows it (better than Hand): pushed up it is stiff (kn), pulled down quicker than it sinks by itself it is almost loose:
    the pull stays under F + k2 * stretch. kn, kp, k2: 1/s2, F: deg/s2, c: 1/s, x: a part that slips after sl deg. share: how much of the wrist's jerk it misses"""
    FOUND = dict(kn=569.0, kp=702.0, F=1031.0, k2=105.0, c=4.2, x=0.0, sl=1.0, share=.98); SLIPS = dict(kn=470.0, kp=600.0, F=580.0, k2=140.0, c=3.15, x=120.0, sl=2.5, share=.98)      # both fit, one with a part that slips

    def __init__(self, q, **k):
        self.k = self.FOUND | k; self.p = self.angle = q; self.pv = self.speed = self.s = 0.0

    def step(self, q, v, h):
        k = self.k; e = q - self.p; f = k["kn"] * e if e < 0 else k["F"] * (1 - math.exp(-e * k["kp"] / k["F"])) + k["k2"] * e; self.s = min(max(self.s, e - k["sl"]), e + k["sl"]); f += k["x"] * (e - self.s)
        self.pv += h * (f + k["c"] * (v - self.pv)); self.p += h * self.pv; self.angle = q - k["share"] * (q - self.p); self.speed = v - k["share"] * (v - self.pv); return self.angle


class Wrist:
    def __init__(self, flex=0.0, roll=0.0, goal=None, home=(FLEX["home"], ROLL["home"]), dt=.001, **kw):
        """flex, roll: deg from level where it stands. goal: the goals it was given last. home: see 6 above"""
        self.joints = [Joint(**(k | dict(home=o)), at=a, goal=g, dt=dt, **kw) for k, a, g, o in zip((FLEX, ROLL), (flex, roll), goal or (None, None), home)]

    def step(self, goal):
        angle = tuple(j.step(g) for j, g in zip(self.joints, goal)); return angle, tuple(round(a / COUNT) * COUNT for a in angle)

    @property
    def speed(self):
        """deg/s, flex and roll. The paddle's middle rises by -.385 cm/s for every deg/s of flex"""
        return tuple(j.speed for j in self.joints)


class Older:
    """a joint of try_bounce.py: spring, damping, friction, a fixed delay"""

    def __init__(self, w, z, rub, home, brk, top, delay, at=0.0, goal=None, dt=.001):
        self.p, self.home, self.dt = (w, z, rub, brk, top), home, dt; goal = at if goal is None else goal; n = max(1, round(delay / dt) + 1); self.wait = deque([goal] * n, maxlen=n); self.q, self.v = at, 0.0

    def step(self, goal):
        w, z, rub, brk, top = self.p; self.wait.append(goal); pull = self.wait[0] - self.q + self.home; v = self.v
        if v == 0 and abs(pull) <= rub * brk:
            return self.q
        nv = v + self.dt * (w * w * (pull - rub * math.copysign(1, v or pull)) - 2 * z * w * v); self.v = 0.0 if nv * v < 0 and abs(pull) <= rub * brk else min(max(nv, -top), top); self.q += self.v * self.dt
        return self.q


MODELS = {"this model": [lambda **k: Joint(**(FLEX | k)), lambda **k: Joint(**(ROLL | k))],
          "LATE": [lambda **k: Older(*(37.0, 1.19, .25, k.pop("home", -1.4), 1.3, 215.0), .045, **k), lambda **k: Older(*(70.0, 1.95, .47, k.pop("home", .4), 1.3, 215.0), .045, **k)],
          "default": [lambda **k: Older(*(21.0, .62, .62, k.pop("home", -1.1), 1.34, 215.0), .008, **k), lambda **k: Older(*(28.0, .85, .51, k.pop("home", .8), 1.2, 120.0), .008, **k)]}
FITTED = ("1227_212833_swing", "1227_213530_swing", "1227_214604_swing", "1227_215104_flick/flick_limit", "1227_215104_flick/flick_no_limit"); HELD = ("1227_213904_tilt", "1227_215845_one")
MORE = (("1227_185738_feel", "fitted"), ("1227_192510_feel", "fitted"), ("1227_200321_feel", "fitted"), ("1227_182721_feel", "HELD OUT"), ("1227_202935_feel", "HELD OUT"))


def load(name):
    import numpy as np
    f = Path(__file__).resolve().parent / "runs" / name; d = np.load(f"{f}.npz" if "/" in name else f / "log.npz"); g = d["log"]; t = g[:, 0]; notes = d["notes"] if "notes" in d.files else None
    read = (notes[:len(t), 0] if notes is not None and len(notes) >= len(t) else np.minimum(t - .0011, np.r_[t[0] - .0012, (np.floor(t[:-1] / .01 + 1e-6) + 1) * .01 + .0004])) + .0005      # the encoders are read at the start of a tick, the goal goes out 1.2 ms later
    first = g[0, 3:5] if name.endswith("no_limit") else np.zeros(2)            # the goal before the round: level, but for the second half of `flick`
    return dict(name=name, t=t, read=read, q=g[:, 1:3], goal=g[:, 3:5], first=first, notes=notes)


def replay(r, j, make, home=None, until=1e9):
    """the recorded goals into a pretend joint -> its angle at each moment the encoder was read"""
    import numpy as np
    k = dict(home=home) if home is not None else {}; m = make(at=float(r["q"][0, j]), goal=float(r["first"][j]), **k); n = int((r["read"] < until).sum()); goals, sent, read = r["goal"][:, j].tolist(), r["t"].tolist(), r["read"].tolist(); out = []; u = float(r["first"][j]); i = k = 0; t = read[0]; old = y = float(r["q"][0, j])
    while i < n:
        while i < n and read[i] <= t:
            out.append(y + (old - y) * (t - read[i]) / .001 if i else y); i += 1
        while k < len(sent) and sent[k] <= t:
            u = goals[k]; k += 1
        old = y; y = m.step(u); t += .001
    return np.array(out)


def speed(t, q):
    import numpy as np
    return np.gradient(np.convolve(np.pad(q, 2, "edge"), np.ones(5) / 5, "valid"), t)


def moving(t, q):
    import numpy as np
    return np.convolve(np.abs(speed(t, q)) > 6, np.ones(21), "same") > 0


def turns(t, q, least=1.0):
    """moments where a movement of at least `least` deg turns round -> [(s, +1 top or -1 bottom)]"""
    import numpy as np
    out = []; lo = hi = 0; way = 0
    for i in range(len(q)):
        if q[i] > q[hi]:
            hi = i
        if q[i] < q[lo]:
            lo = i
        if way >= 0 and q[hi] - q[i] > least:
            k = np.flatnonzero(q[hi:i] >= q[hi] - .09); out += [(float(t[hi + k].mean()), 1)] if way or hi else []; way = -1; lo = i
        elif way <= 0 and q[i] - q[lo] > least:
            k = np.flatnonzero(q[lo:i] <= q[lo] + .09); out += [(float(t[lo + k].mean()), -1)] if way or lo else []; way = 1; hi = i
    return out


def late(t, real, model):
    """ms the model turns round after the real joint, for each turn of the real one (nan: the model does not turn within 120 ms)"""
    import numpy as np
    A, B = turns(t, real), turns(t, model, .5); return np.array([min((1000 * (b - a) for b, s in B if s == k and abs(b - a) < .12), key=abs, default=np.nan) for a, k in A])


def home_of(r, j, make, until=None):
    """the round's own zero: from its first `until` s only, or from all its movements"""
    import numpy as np
    base = make().home
    if until:
        m = r["read"] < until; return min(((np.mean((replay(r, j, make, base + o, until) - r["q"][m, j]) ** 2), base + o) for o in np.arange(-3, 3.01, .25)))[1]
    m = moving(r["t"], r["q"][:, j]); o = base
    for _ in range(2):
        o -= float(np.mean((replay(r, j, make, o) - r["q"][:, j])[m]))
    return o


def main(more=False):
    import numpy as np
    R = [(n, "fitted") for n in FITTED] + [(n, "HELD OUT") for n in HELD] + list(MORE if more else ())
    print("rms error while moving: deg, and deg/s in brackets; then ms by which the model turns round too late (median, middle half; turns it misses)\nEach round has its own zero, for all three models found the same way: fitted rounds from all their movements, held-out rounds from their first 4 s only (after the /: from all movements)\n")
    print(f"{'round':34s}{'model':12s}{'forward/back':25s}{'turns round':32s}{'left/right'}")
    for n, kind in R:
        r = load(n); t = r["read"]
        for name, make in MODELS.items():
            row = []
            for j in (0, 1):
                q = r["q"][:, j]; m = moving(t, q); v = speed(t, q); s = []
                for until in ((None, 4.0) if kind != "fitted" else (None,)):
                    y = replay(r, j, make[j], home_of(r, j, make[j], until)); s.insert(0, f"{np.sqrt(np.mean((y - q)[m] ** 2)):.2f}")
                L = late(t, q, y); ok = L[~np.isnan(L)]; row += [f"{'/'.join(s)} ({np.sqrt(np.mean((speed(t, y) - v)[m] ** 2)):.1f})", f"{np.median(ok):+.0f} ({np.quantile(ok, .25):+.0f} to {np.quantile(ok, .75):+.0f}), misses {np.isnan(L).sum()}/{len(L)}" if len(ok) else "-"]
            print(f"{(n.split('/')[-1] + ' ' + kind) if name == 'this model' else '':34s}{name:12s}{row[0]:25s}{row[1]:32s}{row[2]}", flush=True)
    r = load(HELD[1]); t, hits = r["read"], r["notes"][:len(r["t"]), 6]; k = np.flatnonzero(np.diff(hits) > 0) + 1; up = lambda q: -22.035 * math.pi / 180 * speed(t, q); real = up(r["q"][:, 0])[k]
    print(f"\n{HELD[1]}, HELD OUT: upward speed of the paddle's middle (cm/s) at the {len(k)} moments `hits` goes up, zero from the first 4 s\n{'at s':12s}" + " ".join(f"{x:5.1f}" for x in t[k]) + f"\n{'real':12s}" + " ".join(f"{x:5.0f}" for x in real))
    for name, make in MODELS.items():
        x = up(replay(r, 0, make[0], home_of(r, 0, make[0], 4.0)))[k]; print(f"{name:12s}" + " ".join(f"{v:5.0f}" for v in x) + f"   off by {np.sqrt(np.mean((x - real) ** 2)):.1f} rms, {np.abs(x - real).max():.0f} at worst")


if __name__ == "__main__":
    main("all" in sys.argv[1:])
