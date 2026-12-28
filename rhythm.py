"""Bounces the ball in step with the hand's own swing (the sums are in rhythm.c, compiled on first use). It opens no port and no camera.

What the wrist camera's film showed on 28 Dec 2026: behind the wrist the hand hangs on a play that no encoder sees. Pushed up it is stiff, pulled down quicker than it sinks by itself it is almost
loose. So the paddle can be thrown up well, but it only comes down at about 1000 deg/s2, and a stroke needs a quarter of a second of run-up. Therefore the hand is kept swinging all the time and
every tick the next three hits are planned together: tilt and speed of the hand at the hit, and how far the wrist is ahead of it then, so that the stroke after it still fits.

    r = Rhythm(q, stiff=64, **SETTINGS["beat"])      # q: deg, flex as the encoder shows it, standing still
    r.seen(q, dt)                                    # every tick, dt s after the last one: the encoder now. r.angle: where the hand is, deg
    goal = r.swing(t, level, dt)                     # nobody there: swings in step with hits that would come at t = 0, 1/f, 2/f ... (s)
    goal, roll, at, left = r.ball(b, lean, e, level, dt, new)      # b: x, vx, y, vy, z, vz of the ball now, as in bounce.py. new: first tick of a flight -> goal, roll deg from level, where (cm) and in how many s it lands
    goal = r.still(level, dt)                        # back to level and stay there
"""
from __future__ import annotations

import ctypes as C
import hashlib
import json
import math
import subprocess
from pathlib import Path

import wrist_model as WM

D, d = math.pi / 180, C.c_double; HERE = Path(__file__).parent; HANDS, HITS = 5, 4
HAND = dict(kn=569.0, kp=702.0, F=1031.0, k2=105.0, c=4.2, x=0.0, sl=1.0)      # 1/s2, 1/s2, deg/s2, 1/s2, 1/s: fitted to three rounds of 28 Dec 2026, match with the film .96 to .97 on the halves it was not fitted to
FILE = HERE / "rhythm.json"                             # settings found by tune_rhythm.py, one set for every way to begin


def fields(names, of=d):
    return [(n, of) for n in names.split()]


class Motor(C.Structure):
    _fields_ = fields("lag rub home f z share extra slip") + [("arm", C.c_int), ("wait", C.c_int)] + fields("pl w q v a va sl") + [("late", d * 12)]


class Play(C.Structure):
    _fields_ = fields("kn kp F k2 c x sl")


class Hand(C.Structure):
    _fields_ = fields("p v s")


class Weights(C.Structure):
    _fields_ = fields("tilt speed stretch wspeed level effort acc later freeze calm vweight learn rest soft room step jump most")


class Plan(C.Structure):
    _fields_ = [("w", Weights), ("hands", C.c_int), ("S", Play * HANDS), ("X", Hand * HANDS), ("M", Motor)] + fields("lag rub aw az as_ ae rq rv rl sum off enc encv last goal") + [("u", d * 128), ("at", C.c_int * 128), ("t", d), ("th", d * HITS), ("tv", d * HITS), ("fresh", C.c_int)]


class Aim(C.Structure):
    _fields_ = fields("kp kv aim most hop least fastest per firm") + [("hits", C.c_int)] + fields("e dull reach dome gx gy")


LIB = None


def library():
    global LIB
    if LIB is None:
        src = HERE / "rhythm.c"; out = HERE / "runs" / f"rhythm_{hashlib.sha1(src.read_bytes()).hexdigest()[:10]}.so"
        if not out.exists():
            out.parent.mkdir(exist_ok=True); tmp = out.with_suffix(".new"); subprocess.run(["clang", "-O3", "-ffast-math", "-fno-finite-math-only", "-mcpu=native", "-shared", "-fPIC", "-o", str(tmp), str(src)], check=True); tmp.replace(out)
        LIB = C.CDLL(str(out)); p = C.POINTER(d); LIB.plan.restype = d; LIB.plan.argtypes = [C.POINTER(Plan), C.c_int, p, p, p, d, d]; LIB.begin.argtypes = [C.POINTER(Plan), d]; LIB.seen.argtypes = [C.POINTER(Plan), d, d]; LIB.aims.argtypes = [C.POINTER(Aim), p, d, p, p, p, p, p]
        assert LIB.size() == C.sizeof(Plan), "rhythm.py and rhythm.c do not agree"
    return LIB


def settings(kind="beat"):
    """found by try_rhythm.py; for another hand than that of 28 Dec 2026 its own ones, if `try_rhythm.py fit` has found better ones"""
    own = HERE / "hand.json"; return json.loads(own.read_text()).get("settings", {}).get(kind) or json.loads(FILE.read_text())[kind] if own.exists() else json.loads(FILE.read_text())[kind]


class Rhythm:
    def __init__(self, q, stiff=64.0, hand=None, *, A=1.4, f=3.55, kp=.55, kv=.21, ki=.028, aim=1.3, most=4.0, hop=9.4, wmin=4.0, wmax=47.0, wT=360.0, gv=.92, nmax=3, ath=.65, aw=16.0, ae=.9, et=2.6, avq=150.0, vq=50.0, aq=11.0, au=1450.0, aa=2100.0, hpred=.93, freeze=.017, calm=.01, tv=.0195, isg=1.0, rest=0.0,
                 dw=.055, df=.215, soft=.5, jump=2.0, room=8.0, dull=.0005, dome=0.0, reach=22.0, grow=1.2, **more):
        """The names are those of tune_rhythm.c. A: cm, how far the paddle swings up and down while it waits, f: how often a second"""
        self.lib = library(); F = WM.FLEX; k = 1.0 if stiff is None else stiff / 32; self.f, self.A, self.grow, self.ki, self.aim_, self.reach, self.dull = f, A, grow, ki, aim, reach, dull; p = self.p = Plan(); fr, z, share, extra, slip = F["arm"]
        p.w = Weights(ath, aw, ae, vq, et, au, aa, hpred, freeze, calm, avq, isg, rest, soft, aq, tv, jump, room); p.hands = HANDS if dw > 0 else 1; p.M = Motor(F["lag"] / k, F["rub"] / k, 0.0, fr, z, share, extra, slip, 1, round(WM.DELAY / .001) + 1); p.lag, p.rub, p.aw, p.az, p.as_, p.ae = F["lag"] / k, F["rub"] / k, fr, z, share, extra
        n = HAND | (hand or {}); S = [dict(n) for _ in range(HANDS)]; S[1]["kn"] *= 1 + 2 * dw; S[1]["kp"] *= 1 + 2 * dw; S[2]["kn"] *= 1 - 2 * dw; S[2]["kp"] *= 1 - 2 * dw; S[3]["F"] *= 1 + df; S[4]["F"] *= 1 - df
        for i, s in enumerate(S):                              # a hand 11 % stiffer, 11 % softer, one that comes down quicker, one slower: the plan has to do for all of them
            p.S[i] = Play(**s)
        self.a = Aim(kp, kv, aim, most, hop, wmin, wmax, wT, gv, int(nmax), .67, dull, reach, dome, 0.0, 0.0); self.lib.begin(C.byref(p), float(q)); self.T0 = 0.0

    def seen(self, q, dt):
        self.lib.seen(C.byref(self.p), float(q), min(float(dt), .3))      # after a long gap: as if it had been .3 s

    @property
    def angle(self):
        return self.p.X[0].p

    @property
    def speed(self):
        return self.p.X[0].v

    def _plan(self, hits, level, dt):
        n = len(hits); A = d * HITS
        if not (math.isfinite(self.p.rq) and math.isfinite(self.p.M.q) and math.isfinite(self.p.X[0].p)):
            raise ValueError("the planner has lost its way")
        return float(self.lib.plan(C.byref(self.p), n, A(*[h[0] for h in hits]), A(*[h[1] for h in hits]), A(*[h[2] for h in hits]), float(level), float(dt)))

    def still(self, level, dt):
        return self._plan([], level, dt)

    def swing(self, t, level, dt, since=9.0):
        """since: s since it began to swing: grows to the full swing within `grow` s"""
        T = 1 / self.f; first = T - t % T; first += T * (first < .03); v = -self.A * 2 * math.pi * self.f * min(since / self.grow, 1.0) / self.reach / D; return self._plan([(first + k * T, level, v) for k in range(self.a.hits)], level, dt)

    def ball(self, b, lean, e, level, dt, new, passive=False, slack=0.0):
        """lean: not used for the goal (level holds it). passive: no stroke at the next hit: there is no time left for a run-up. slack: deg by which the hand hangs lower at a hit than it is sent"""
        A = d * HITS; tt, tilt, up, roll, at = A(), A(), A(), d(), (d * 2)(); a = self.a; a.e = e; n = self.lib.aims(C.byref(a), (d * 6)(*b), 0.0 if new else self.T0, tt, tilt, up, C.byref(roll), at)
        if new:
            self.T0 = tt[0]
        if passive:
            tilt[0] = up[0] = 0.0
        self.want = tilt[0], up[0]; hits = [(tt[i], level + tilt[i] - slack, -up[i] / (self.reach + (at[0] if i == 0 else 0)) / D) for i in range(n)]; return self._plan(hits, level, dt), roll.value, (at[0], at[1]), tt[0]
    want = 0.0, 0.0

    def landed(self, x, y):
        """after every hit: what keeps drawing the ball to one side is learned (deg)"""
        self.a.gx += self.ki * (x - self.aim_); self.a.gy += self.ki * y; self.a.gx, self.a.gy = min(max(self.a.gx, -2.0), 2.0), min(max(self.a.gy, -2.0), 2.0)

    def again(self, keep=.75):
        """another ball: most of it is kept"""
        self.a.gx *= keep; self.a.gy *= keep
