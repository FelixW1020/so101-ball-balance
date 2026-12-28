"""Does the hand really move as the program believes? Read from the room in the wrist camera's film of a round. It opens no port and no camera.

    source ~/so101/config.sh; $PY hand.py runs/<round> [--keep]      # about a minute. --keep: the round's own hand is written to hand.json and used from then on (if it is clearly better)
    $PY hand.py forget                                               # back to the hand of 28 Dec 2026

Behind the wrist the hand hangs on a play no encoder sees (wrist_model.OneSided). The room far away turns in the film as the hand does. Each half of the round is judged with the fit of the other half."""
from __future__ import annotations

import ctypes as C
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
import rhythm  # noqa: E402

CAM, H, SHARE, HERE = .048, .001, .98, Path(__file__).parent; FILE = HERE / "hand.json"; KEYS = ("kn", "kp", "F", "k2", "c"); dp = C.POINTER(C.c_double)


def path(q, k):
    """encoder every ms -> hand"""
    L = rhythm.library(); L.path.argtypes = [dp, C.c_int, C.c_double, C.POINTER(rhythm.Play), C.c_double, dp]; L.path.restype = None
    q = np.ascontiguousarray(q, float); o = np.empty_like(q); L.path(q.ctypes.data_as(dp), len(q), H, C.byref(rhythm.Play(**(rhythm.HAND | k))), SHARE, o.ctypes.data_as(dp)); return o


def turns(run):
    """-> dict: T, B: when each picture and the one before it were taken; y: deg the room turned between them; tt, q: the encoders every ms"""
    import cv2  # noqa: F401
    import kin
    import sway
    Z = np.load(run / "log.npz"); J, when = Z["joints"], Z["pictures"]; t, q = J[:, 0] - float(Z["began"]), kin.fk(J[:, 1:6])[0][:, 2]; good = np.r_[True, np.diff(t) > 0]; t, q = t[good], q[good]; keep = run / "turns.npz"
    if keep.exists():
        R = np.load(keep)["R"]
    else:
        f = json.loads((HERE / "shape.json").read_text())["f"]; use = np.flatnonzero((when > t[0]) & (when < t[-1] + CAM)); a, b = int(use[0]), int(use[-1]) + 1; cuts = np.linspace(a, b, 9).astype(int)
        with ProcessPoolExecutor(8) as pool:
            R = np.array(sum(pool.map(sway.part, [str(run / "wrist.mp4")] * 8, cuts[:-1], np.minimum(cuts[1:] + 1, b), [f] * 8), []))
        np.savez(keep, R=R)
    k = R[:, 0].astype(int); ok = (R[:, 3] < 1) & (k > 0) & (k < len(when)); k, R = k[ok], R[ok]; tt = np.arange(t[0], t[-1], H); Q = np.interp(tt, t, q); g = np.exp(-.5 * (np.arange(-12, 13) / 5) ** 2); Q = np.convolve(np.pad(Q, 12, "edge"), g / g.sum(), "valid")
    T, B = when[k], when[k - 1]; busy = np.array([np.ptp(q[(t > a - .5 - CAM) & (t < a - CAM)]) if ((t > a - .5 - CAM) & (t < a - CAM)).sum() > 5 else 0 for a in T]) > 1; return dict(T=T, B=B, y=R[:, 1], tt=tt, q=Q, ok=busy & (T > tt[0] + .6) & (T < tt[-1]) & (T - B < .05))


def seen(d, hand):
    """what the film would show of this hand"""
    return np.interp(d["T"] - CAM, d["tt"], hand) - np.interp(d["B"] - CAM, d["tt"], hand)


def judge(d, k, use):
    """match, left over (deg from one picture to the next), how large the film's movement is against the believed one"""
    m, y = seen(d, path(d["q"], k))[use], d["y"][use]; return float(np.corrcoef(m, y)[0, 1]), float(np.median(np.abs(y - m)) * 1.48), float((m * y).sum() / (m * m).sum())


def fit(d, use, start=None):
    """the hand that fits these pictures; every number is held within reason: a round without a ball does not show everything"""
    from scipy.optimize import minimize
    s = {k: (start or rhythm.HAND)[k] for k in KEYS}; sd = dict(kn=.25, kp=.3, F=.3, k2=.5, c=.4)
    def cost(x):
        k = {n: s[n] * np.exp(v) for n, v in zip(KEYS, x)}; return np.minimum(np.abs(d["y"] - seen(d, path(d["q"], k))), 3)[use].mean() + .012 * sum((v / sd[n]) ** 2 for n, v in zip(KEYS, x))
    r = min((minimize(cost, x0, method="Nelder-Mead", options=dict(maxiter=350, xatol=.005, fatol=.0002, adaptive=True)) for x0 in (np.zeros(5), np.array([.1, -.1, -.2, .2, 0]))), key=lambda r: r.fun); return {n: round(float(s[n] * np.exp(v)), 2) for n, v in zip(KEYS, r.x)}


def check(run, keep=False, say=print):
    d = turns(Path(run)); half = (d["T"] // 2).astype(int) % 2 == 0; ok = d["ok"]; now = current(); say(f"{ok.sum()} pictures while the wrist works")
    if ok.sum() < 90:
        say("too few to judge"); return None
    alone = float(np.corrcoef(seen(d, d["q"])[ok], d["y"][ok])[0, 1]); m, e, s = judge(d, now, ok); say(f"the hand as believed: match with the film {m:.3f} (encoders alone {alone:.3f}), left over {e:.2f} deg a picture; the film shows {s:.0%} of the believed movement")
    A, B = fit(d, ok & half), fit(d, ok & ~half); a, b = judge(d, A, ok & ~half), judge(d, B, ok & half); new = fit(d, ok); say(f"a hand fitted to one half of the round, judged on the other: match {a[0]:.3f} and {b[0]:.3f}, left over {a[1]:.2f} and {b[1]:.2f}, movement {a[2]:.0%} and {b[2]:.0%}"); better = (a[1] + b[1]) / 2 < .95 * e
    say(f"  fitted: {new}\n  believed: { {k: (rhythm.HAND | now)[k] for k in KEYS} }"); say("THE HAND MOVES AS BELIEVED." if m > .93 and .9 < s < 1.1 else "The fitted hand does." if min(a[0], b[0]) > .93 else "THE MODEL DOES NOT FIT THIS ROUND: do not trust the simulation.")
    if keep and better and m < .93 and min(a[0], b[0]) > .9 and all(.88 < v < 1.12 for v in (a[2], b[2])):
        FILE.write_text(json.dumps(new | dict(run=Path(run).name)) + "\n"); say("the fitted hand is clearly better: written to hand.json, used from now on")
    elif keep:
        say("nothing changed: " + ("the believed hand fits well enough" if m >= .93 else "no fitted hand is clearly better and right in size"))
    return dict(match=m, left=e, size=s, new=new, better=better)


def current():
    """the hand in use: hand.json if there is one, otherwise nothing special"""
    return {k: v for k, v in json.loads(FILE.read_text()).items() if k in KEYS} if FILE.exists() else {}


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[:1] == ["forget"]:
        FILE.unlink(missing_ok=True); sys.exit("back to the hand of 28 Dec 2026")
    if not a:
        sys.exit(__doc__)
    check(a[0], "--keep" in a)
