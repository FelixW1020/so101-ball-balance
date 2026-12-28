"""How much does the hand sway behind the wrist's jerks, unseen by the encoders? Read from the room in the wrist camera's film. It opens no port and no camera.

    source ~/so101/config.sh; $PY sway.py runs/<round> [--first N]      # about 30 s. N: film picture of the first one in the log; only rounds before 27 Dec, 23:45 need it

hand = q - share (q - p), p = q through a soft spring (wrist_model.Hand). share 0: the hand does what the encoders say. The room far away turns in the film as the hand does.
Fitted on every other 3 s, judged on the rest."""
from __future__ import annotations

import json
import math
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

CAM, HERE = .048, Path(__file__).parent          # s, the camera's delay: found again on the roll joint, which does not sway
PATCHES = [(x, y) for x in range(8, 210, 50) for y in range(4, 130, 36)] + [(x, y) for x in range(512, 580, 34) for y in range(4, 130, 36)] + [(x, y) for x in range(216, 460, 54) for y in (4, 40)]      # beside and above the paddle, 640 x 360


def turn(p, q):
    """small turn (rad) that carries the rays p to q, stubborn against wrong matches; what is left over"""
    w = np.ones(len(p))
    for _ in range(12):
        A = np.vstack([np.array([[0, a[2], -a[1]], [-a[2], 0, a[0]], [a[1], -a[0], 0]]) * k for a, k in zip(p, w)]); r = np.linalg.lstsq(A, ((q - p) * w[:, None]).ravel(), rcond=None)[0]
        e = np.linalg.norm(q - p - np.cross(r, p), axis=1); w = np.minimum(1, 1.2 * (1.48 * np.median(e) + 1e-4) / np.maximum(e, 1e-9))
    return r, np.median(e)


def part(film, a, b, f):
    """pictures a to b of the film -> number, pitch, roll (deg since the picture before), what is left over"""
    cv2.setNumThreads(1); c = cv2.VideoCapture(film); c.set(1, a); was, out = None, []; w, h = 56, 44
    ray = lambda P: (lambda v: v / np.linalg.norm(v, axis=1, keepdims=True))(np.column_stack([(P[:, 0] - 320) / f, (P[:, 1] - 180) / f, np.ones(len(P))]))
    for k in range(a, b):
        ok, img = c.read()
        if not ok:
            break
        g = cv2.GaussianBlur(cv2.cvtColor(cv2.resize(img, (640, 360), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY), (0, 0), 1.3).astype(np.float32); P, Q = [], []
        for x, y in PATCHES if was is not None else ():
            p = was[y:y + h, x:x + w]
            if p.std() < 8:
                continue
            y0, x0 = max(0, y - 70), max(0, x - 22); r = cv2.matchTemplate(g[y0:min(185, y + h + 70), x0:min(640, x + w + 22)], p, cv2.TM_CCOEFF_NORMED); _, v, _, (i, j) = cv2.minMaxLoc(r)
            if v > .88 and 0 < j < r.shape[0] - 1 and 0 < i < r.shape[1] - 1:
                fine = lambda a, b: .5 * (a - b) / (a - 2 * v + b + 1e-9); P.append((x + w / 2, y + h / 2)); Q.append((x0 + i + fine(r[j, i - 1], r[j, i + 1]) + w / 2, y0 + j + fine(r[j - 1, i], r[j + 1, i]) + h / 2))
        was = g
        if len(P) >= 4:
            r, e = turn(ray(np.array(P)), ray(np.array(Q))); out.append((k, *np.degrees(r[[0, 2]]), math.degrees(e)))
    return out


def hand(q, sway, h):
    from scipy.signal import cont2discrete, lfilter
    f, z, share = sway; b, a, _ = cont2discrete(([-share, 0, 0], [1, 2 * z * f, f * f]), h, "bilinear"); return q + lfilter(b.ravel(), a, q - q[0])


def fit(T, before, y, t, q):
    """T, before: when each picture and the one before it were taken; y: deg the room turned between them -> (rad/s, damping, share), matches on the unseen half: with the sway, without; pictures"""
    from scipy.optimize import minimize
    h = .002; tt = np.arange(t[0], t[-1], h); Q = np.interp(tt, t, q); g = np.exp(-.5 * (np.arange(-6, 7) / 2.5) ** 2); Q = np.convolve(np.pad(Q, 6, "edge"), g / g.sum(), "valid"); d = lambda m: np.interp(T, tt, m) - np.interp(before, tt, m)
    work = np.array([np.ptp(q[(t > a - .45) & (t < a)]) if ((t > a - .45) & (t < a)).any() else 0 for a in T]) > 1; ok = work & (T > t[0] + .5) & (T < t[-1]) & (T - before < .05); half = (T // 3).astype(int) % 2 == 0; got = []
    if ok.sum() < 60:
        raise SystemExit(f"only {ok.sum()} pictures while the wrist works: too few")
    for a, b in ((ok & half, ok & ~half), (ok & ~half, ok & half), (ok, ok)):
        off = lambda p: np.minimum(np.abs(y - d(hand(Q, (abs(p[0]) + 2, abs(p[1]), p[2]), h)))[a], 8).mean(); r = min((minimize(off, (f, .2, c), method="Nelder-Mead", options=dict(maxiter=160, xatol=.01, fatol=.001)) for f in (15, 26) for c in (.1, .7)), key=lambda r: r.fun)
        s = abs(r.x[0]) + 2, abs(r.x[1]), r.x[2]; got.append((s, *(np.corrcoef(m[b], y[b])[0, 1] for m in (d(hand(Q, s, h)), d(Q)))))
    return got, int(ok.sum())


def main(run, first=None):
    Z = np.load(run / "log.npz"); L = Z["log"]; f = json.load(open(HERE / "shape.json"))["f"]; film = str(run / "wrist.mp4"); n = int(cv2.VideoCapture(film).get(7)); t, q = L[:, 0], L[:, 1]; J = Z["joints"] if "joints" in Z.files else []
    if len(J):                                          # the clock of `log` starts again with every part of a test, this one does not
        import kin
        t, q = J[:, 0] - float(Z["began"]), kin.fk(J[:, 1:6])[0][:, 2]; k = np.r_[True, np.diff(t) > 0]; t, q = t[k], q[k]
    if first is None:
        if "pictures" not in Z.files or not len(Z["pictures"]):
            raise SystemExit("this round did not write down when its pictures came: give --first")
        when = Z["pictures"]
    else:
        P = L[~np.isnan(L[:, 5]), 5]; when = np.full(n, np.nan); k = min(len(P), n - first); when[first:first + k] = P[:k]
    use = np.flatnonzero((when > t[0]) & (when < t[-1] + CAM)); a, b = int(use[0]), int(use[-1]) + 1; cuts = np.linspace(a, b, 7).astype(int)
    with ProcessPoolExecutor(6) as pool:
        R = np.array(sum(pool.map(part, [film] * 6, cuts[:-1], np.minimum(cuts[1:] + 1, b), [f] * 6), []))
    k = R[:, 0].astype(int); good = (R[:, 3] < 1) & (k > a); k, R = k[good], R[good]; got, m = fit(when[k] - CAM, when[k - 1] - CAM, R[:, 1], t, q)
    for (s, w, wo), name in zip(got, ("first half -> second", "second half -> first", "all")):
        print(f"{name}: share {s[2]:.2f}, {s[0] / 2 / math.pi:.1f} swings a second, damping {s[1]:.2f} | match with the room {w:.2f}, encoders alone {wo:.2f}")
    if len(J):
        print("the joints moved by (deg, 1 to 99 %):", dict(zip(("base", "shoulder", "elbow", "wrist flex", "wrist roll"), np.ptp(np.quantile(J[:, 1:], [.01, .99], 0), 0).round(2).tolist())))
    print(f"{m} pictures. THE HAND SWAYS BY {got[2][0][2]:.0%} OF EVERY JERK. In the simulation the ball needs less than 10 to 20 % to be bounced for long.")


if __name__ == "__main__":
    main(Path(sys.argv[1]), int(sys.argv[sys.argv.index("--first") + 1]) if "--first" in sys.argv else None)
