"""A pretend arm, paddle, ball and camera, to tune and test the controller before the real arm moves.

    $PY sim.py test                  # the saved gains on 400 arms, 60 s each -> how many keep the ball
    $PY sim.py tune                  # search for better gains (about a minute) -> gains.json
    $PY sim.py what                  # which unknown hurts most: one thing made worse at a time

The joints behave as measured on this arm in the drawing project (stick, rub, lag: pet_portraits/arm/joints_model.json, 26 Dec 2026).
The wrist roll was never measured there, nor any joint with a paddle's weight, so every arm here draws its own numbers from wide ranges.
"""
from __future__ import annotations

import json
import sys
from dataclasses import asdict, replace
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
from control import ROLL, TICK, TUNED, Balancer, Gains  # noqa: E402

FILE = Path(__file__).resolve().parent / "gains.json"
SUB = 4                                      # physics steps per tick
DT = TICK / SUB
FRAME = 1 / 30
EDGE = 7.0                                   # cm from the middle: a ball further out has fallen (blade about 15 cm across)
STEP = 360 / 4095                            # deg: the finest goal and reading


def arms(n, rng, **fix):
    """n different set-ups. Each number (n,) or (n, 2)."""
    u = lambda lo, hi, *s: rng.uniform(lo, hi, (n, *s))
    p = dict(rub=u(.15, .9, 2),              # deg of pull that friction eats while moving
             stick=u(1.0, 1.5, 2),           # times that to break loose
             lag=u(.03, .07, 2),             # s
             bus=u(.005, .02),               # s before a goal does anything
             sag=u(-2.5, 2.5, 2),            # deg the weight pulls the joint off its goal
             lean=u(-1.5, 1.5, 2),           # deg the paddle is off level, left after calibration
             drag=u(.002, .02),              # rolling resistance (hard board .002, soft rubber .02)
             cam=u(.07, .15),                # s: the camera's delay; the controller believes its own number
             noise=u(.03, .15, 2),           # cm per picture
             scale=u(.88, 1.12, 2),          # the camera's cm are not quite cm
             turn=u(-6, 6),                  # deg the camera's axes are turned
             lost=u(0, .06),                 # share of pictures without a ball
             x0=u(-3, 3, 2), v0=u(-4, 4, 2))
    for k, v in fix.items():
        p[k] = np.broadcast_to(np.asarray(v, float), p[k].shape).copy()
    return p


def run(gains: Gains, p, seconds, rng, kick=0.0, target=None, keep=False, believed_delay_right=False):
    """-> fell (n,) s (inf if never), rms distance after 3 s (n,) cm, mean |change of goal| (n,) deg per tick, paths if keep"""
    n = len(p["bus"])
    if believed_delay_right:
        gains = replace(gains, cam_delay=p["cam"])
    c = Balancer(gains, n)
    q = p["sag"] * 0.0 + rng.uniform(-.3, .3, (n, 2)); moving = np.zeros((n, 2), bool)
    x, v = p["x0"].copy(), p["v0"].copy()
    T = int(seconds / TICK); goals = np.zeros((n, 8, 2)); late = np.round(p["bus"] / DT).astype(int); row = np.arange(n)
    fell = np.full(n, np.inf); sq = np.zeros(n); cnt = 0; work = np.zeros(n); last = np.zeros((n, 2)); log = []
    phase = rng.uniform(0, FRAME, n); shot = np.zeros(n, int); queue_t = np.full((n, 8), np.inf); queue = np.zeros((n, 8, 2))
    ca, sa = np.cos(np.deg2rad(p["turn"])), np.sin(np.deg2rad(p["turn"])); k_lag = 1 - np.exp(-DT / p["lag"])
    for t in range(T):
        now = t * TICK
        # camera: take a picture, deliver it later
        take = now >= phase + shot * FRAME
        if take.any():
            s = shot % 8; m = np.stack([ca * x[:, 0] - sa * x[:, 1], sa * x[:, 0] + ca * x[:, 1]], 1) * p["scale"] + rng.normal(0, 1, (n, 2)) * p["noise"]
            ok = take & (rng.random(n) > p["lost"])
            queue[row[take], s[take]] = m[take]
            queue_t[row[take], s[take]] = np.where(ok, now + p["cam"] + rng.exponential(.003, n), np.inf)[take]
            shot = shot + take
        ready = queue_t <= now; new = ready.any(1); j = np.where(ready, queue_t, -np.inf).argmax(1)
        ball = queue[row, j]; queue_t[ready] = np.inf
        read = np.round(q / STEP) * STEP
        tgt = target(now) if target else None
        goal = np.round(c.tick(read, ball, new, tgt) / STEP) * STEP
        work += np.abs(goal - last).mean(1); last = goal
        if kick and t and t % 1000 == 0:                       # a finger push every 10 s
            a = rng.uniform(0, 2 * np.pi, n); v = v + kick * np.stack([np.cos(a), np.sin(a)], 1)
        goals = np.concatenate([goals[:, 1:], goal[:, None]], 1)
        for u in range(SUB):
            back = np.ceil(np.maximum(late - u, 0) / SUB).astype(int)
            pull = goals[row, 7 - np.minimum(back, 7)] - q + p["sag"]
            moving = np.where(moving, np.abs(pull) > p["rub"], np.abs(pull) > p["rub"] * p["stick"])
            q = q + np.sign(pull) * np.maximum(0, np.abs(pull) - p["rub"]) * moving * k_lag
            drive = ROLL * (q + p["lean"]); hold = (ROLL * 180 / np.pi * p["drag"])[:, None]
            speed = np.linalg.norm(v, axis=1, keepdims=True); d = np.linalg.norm(drive, axis=1, keepdims=True)
            still = (speed < hold * DT * 1.5) & (d < hold)
            a = drive - hold * np.where(speed > 1e-6, v / np.maximum(speed, 1e-6), drive / np.maximum(d, 1e-6))
            v = np.where(still, 0, v + a * DT); x = x + v * DT
        r = np.linalg.norm(x, axis=1)
        fell = np.where((r > EDGE) & np.isinf(fell), now, fell)
        out = np.isfinite(fell)[:, None]; x, v = np.where(out, 0, x), np.where(out, 0, v)
        if now > 3:
            off = x - (np.asarray(tgt[0]) if tgt is not None else 0.0); sq += (off ** 2).sum(1); cnt += 1
        if keep:
            log.append((x.copy(), q.copy(), c.want.copy(), c.b.copy()))
    paths = [np.stack(a) for a in zip(*log)] if keep else None
    return fell, np.sqrt(sq / max(cnt, 1)), work / T, paths


def load() -> Gains:
    return Gains(**json.loads(FILE.read_text())) if FILE.exists() else Gains()


def cost(fell, rms, work):
    return 12 * np.isfinite(fell) + np.minimum(rms, 5) + 1.0 * work


def tune(rounds=9, many=36, each=48, seconds=14, seed=0):
    rng = np.random.default_rng(seed); g0 = Gains()
    mu = np.array([getattr(g0, k) for k in TUNED]); sd = mu * .4 + .02
    lo = np.array([.8, .4, 4, .1, 0, 0, 0, 0]); hi = np.array([6, 1.8, 40, 5, .15, 1.5, 15, .8]); best = (np.inf, mu)
    for r in range(rounds):
        P = np.clip(mu + sd * rng.normal(size=(many, len(mu))), lo, hi); P[0] = best[1]
        p = arms(each, np.random.default_rng(100 + r)); tile = {k: np.concatenate([v] * many) for k, v in p.items()}
        G = replace(g0, **{k: np.repeat(P[:, i], each) for i, k in enumerate(TUNED)})
        f, e, w, _ = run(G, tile, seconds, np.random.default_rng(200 + r), kick=6.0)
        c = cost(f, e, w).reshape(many, each).mean(1); o = np.argsort(c); best = c[o[0]], P[o[0]].copy()
        top = P[o[:many // 5]]; mu, sd = .3 * mu + .7 * top.mean(0), .3 * sd + .7 * top.std(0) + .01 * mu
        print(f"round {r + 1}: cost {c[o[0]]:.2f}, falls {np.isfinite(f).reshape(many, each).mean(1)[o[0]]:.0%}, mean of all {c.mean():.2f}", flush=True)
    g = replace(g0, **{k: round(float(v), 4) for k, v in zip(TUNED, mu)}); FILE.write_text(json.dumps(asdict(g), indent=1) + "\n"); print(g)


def report(name, g, p, seconds, seed=1, **kw):
    f, e, w, _ = run(g, p, seconds, np.random.default_rng(seed), **kw); ok = np.isinf(f)
    print(f"{name:42s} kept {ok.mean():5.0%}   off target {np.median(e[ok]) if ok.any() else np.nan:.2f} cm (median), {np.quantile(e[ok], .9) if ok.any() else np.nan:.2f} (1 in 10 worse)", flush=True)


if __name__ == "__main__":
    what = sys.argv[1] if len(sys.argv) > 1 else ""
    if what == "tune":
        tune()
    elif what == "test":
        g = load(); p = arms(400, np.random.default_rng(999))
        report("60 s", g, p, 60)
        report("60 s, delay measured", g, p, 60, believed_delay_right=True)
        report("60 s, delay measured, a push every 10 s", g, p, 60, believed_delay_right=True, kick=10.0)
        w = 2 * np.pi / 6
        circle = lambda t: (3 * np.array([np.cos(w * t), np.sin(w * t)]), 3 * w * np.array([-np.sin(w * t), np.cos(w * t)]), -3 * w * w * np.array([np.cos(w * t), np.sin(w * t)]))
        report("60 s, circle of 3 cm in 6 s", g, p, 60, believed_delay_right=True, target=circle)
    elif what == "what":
        g = load(); R = lambda: np.random.default_rng(7); mid = dict(rub=.3, stick=1.2, lag=.045, bus=.01, drag=.008, cam=.11, noise=.07, scale=1.0, turn=0.0, lost=.02)
        report("a middling arm", g, arms(150, R(), **mid), 30)
        for k, vals in dict(cam=(.07, .15, .20, .25), rub=(.6, .9, 1.3), lag=(.07, .10), drag=(.002, .02), noise=(.15, .3), scale=(.8, 1.25), turn=(10., 20.), lost=(.1, .3)).items():
            for x in vals:
                report(f"  {k} = {x}", g, arms(150, R(), **(mid | {k: x})), 30)
                if k == "cam":
                    report(f"  {k} = {x}, and the controller knows", g, arms(150, R(), **(mid | {k: x})), 30, believed_delay_right=True)
    else:
        sys.exit(__doc__)
