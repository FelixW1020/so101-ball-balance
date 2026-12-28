"""Plans wrist flex and the ball together, several hits ahead (the sums are in ahead.c, compiled on first use). It opens no port and no camera.

    a = Ahead(q)                               # q: deg, flex as the encoder shows it
    a.seen(goal, q, dt)                        # every tick: the goal sent last, the encoder now
    goal = a.plan(ball, lean, f0, e, dt, new)  # ball: (x, vx, spin, z, vz, y, tilt sideways rad), as in bounce.py; the goal for now"""
from __future__ import annotations

import ctypes as C
import hashlib
import math
import os
import subprocess
from pathlib import Path

import numpy as np

import wrist_model as WM
from swing import Follower

NG = int(os.environ.get("AHEAD_GOALS", 9)); NP = 2 * NG - 1; d = C.c_double


class State(C.Structure):
    _fields_ = [(n, d) for n in "cap lag rub home f z share extra slip stick pl w q v a va sl g".split()] + [("late", d * 8)] + [(n, d) for n in "bx bvx bs bz bvz y roll reach f0 lean dome e0 dull grip step lo hi want aim h tmax wv wup wx wvx weff wtilt tick doubt hf hz hshare hp hv wlow".split()] + [("hits", C.c_int), ("nlate", C.c_int)]


def library():
    src = Path(__file__).with_name("ahead.c"); out = Path(__file__).with_name("runs") / f"ahead_{hashlib.sha1(src.read_bytes() + bytes([NG])).hexdigest()[:10]}.so"
    if not out.exists():
        out.parent.mkdir(exist_ok=True); tmp = out.with_suffix(f".{np.random.randint(1 << 30)}"); subprocess.run(["clang", "-O3", "-ffast-math", "-mcpu=native", "-shared", f"-DNG={NG}", "-fPIC", "-o", str(tmp), str(src)], check=True); tmp.replace(out)
    lib = C.CDLL(str(out)); p = C.POINTER(d); lib.run.restype = lib.better.restype = d; lib.run.argtypes = [C.POINTER(State), p, p]; lib.better.argtypes = [C.POINTER(State), p, p, C.c_int, C.c_int, C.c_int, d, d]; return lib


LIB = None


class Ahead:
    def __init__(self, q, home=-.4, height=4.5, aim=3.0, room=8.0, step=2.0, hits=4, many=130, rounds=4, first=7, h=.003, dull=.002, grip=.55, dome=0.0, reach=22.0, **weights):
        global LIB
        LIB = LIB or library(); LIB.again(1); self.f = Follower(WM.FLEX, q, home); F = WM.FLEX; self.room, self.many, self.rounds, self.first = room, many, rounds, first; self.p = self.sd = None; self.last = q; self.cost = 0.0
        s = self.s = State(cap=WM.CAP, lag=F["lag"], rub=F["rub"], stick=WM.STICK, reach=reach, dome=dome, dull=dull, grip=grip, step=step * 100, want=math.sqrt(2 * 981 * height), aim=aim, h=h, tmax=weights.pop("tmax", 1.1), hits=hits, nlate=max(1, round(WM.DELAY / h)), tick=.01, **(dict(wv=.01, wup=.004, wx=.15, wvx=.001, weff=.0005, wtilt=0.0, doubt=0.0) | weights)); s.f, s.z, s.share, s.extra, s.slip = F["arm"]

    def seen(self, goal, q, dt):
        self.f.seen(goal, q, dt); self.last = goal

    def plan(self, ball, lean, f0, e, dt, new, hand=None):
        s, j = self.s, self.f.j; s.pl, s.w, s.q, s.v, s.a, s.va, s.sl, s.home, s.g = j.plan, j.fast, j.q, j.v, j.a, j.va, j.slid, j.home, self.last; s.bx, s.bvx, s.bs, s.bz, s.bvz, s.y, s.roll = ball; s.lean, s.f0, s.e0 = lean, f0, e; level = -lean * 180 / math.pi
        if hand:                                               # the sway that no encoder sees
            s.hf, s.hz, s.hshare, s.hp, s.hv = hand.f, hand.z, hand.share, hand.p, hand.pv
        s.lo, s.hi = level - self.room, level + self.room
        for i in range(8):
            s.late[i] = self.last
        rounds = self.rounds
        if self.p is None:                                     # down until shortly before the hit, up, down again ...
            T = (s.bvz + math.sqrt(max(s.bvz ** 2 + 2 * 981 * max(s.bz, 0), 1))) / 981; p = [level + 2, max(T - .07, .0)]; beat = .17 * s.want / 93.96      # s from hit to hit, longer for higher hops
            for k in range(NG):
                p += [level - 4.5, T + beat * k + .005, level + 3, T + beat * (k + 1) - .07 * s.want / 93.96]
            self.p, self.sd = np.array(p[:NP], float), np.array(([2.5, .03] * NG)[:NP]); rounds = self.first
        else:
            self.p[1::2] -= dt
            while self.p[1] < 0:                               # this change is done: the row moves up, and gets a new end like the one two before
                q = self.p; n = 2 * NG - 4; self.p = np.concatenate([q[2:], [q[-2] + .09 * s.want / 93.96, q[-3]]]); self.sd = np.concatenate([self.sd[2:], [.03, 2.0]])
            self.sd = np.maximum(self.sd, ([.5, .006] * NG)[:NP])
        P, U = (d * NP)(*self.p), (d * NP)(*self.sd); self.cost = LIB.better(C.byref(s), P, U, self.many, 14, rounds, .15, .002); self.p, self.sd = np.array(P), np.array(U)
        return float(np.clip(self.p[0] if self.p[1] > s.tick / 2 else self.p[2], s.lo, s.hi))
