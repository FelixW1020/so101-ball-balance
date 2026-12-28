"""Tries and tunes the swinging bounce (rhythm.c) on a quick pretend arm (tune_rhythm.c): thousands of balls a minute, the arm, ball and camera drawn anew for each. It opens no port and no camera.

    $PY tune_rhythm.py try [beat|swing|still] [n] [key=value ...]      # how many balls make 10 in a row
    $PY tune_rhythm.py tune beat 300 out.json [start.json] [key=value ...]      # looks for better settings for 300 s
    $PY tune_rhythm.py errors beat              # which error costs the most balls
beat: the paddle swings before the ball comes and the ball lands in step with it (`lsd`: how far off, deg; 360 = one swing). swing: it swings, the ball comes at any moment. still: the paddle waits still."""
import ctypes as C
import json
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent; SRC = (HERE / "tune_rhythm.c").read_text(); dp = C.POINTER(C.c_double); CORES = 11
NAMES = [n.strip()[:-1] for n in re.sub(r"//[^\n]*", "", re.search(r"enum \{(.*?), NPAR", SRC, re.S).group(1)).split(",")]; K = {n: i for i, n in enumerate(NAMES)}
WORLD = dict(e0=.64, e1=.71, dull=0, dull1=.001, en=.03, slip=.4, spread=1, kick=.3, dome=.1, d0=8, d1=11, off=1.5, tick=.0133, secs=9, lean=.7, ex=.4, ev=6, evz=6, fx=.2, fv=1.5, fvz=2, stiff=2, sroll=1, home=1, late=.08, mt=.04, camj=.003, notice=.115, estk=-1, low=2.5, warm=1.8, row=30)
KNOWN = dict(ex=0, ev=0, evz=0, fx=0, fv=0, fvz=0, kick=0, en=0, lean=0, camj=0, dw=0, home=0, estk=0)
COMES = dict(beat=dict(start=1, lsd=35), swing=dict(start=1, lsd=-1), still=dict(start=0, lsd=-1))
PLAY = dict(A=1.4, f=3.55, land=0, kp=.55, kv=.21, ki=.028, aim=1.3, most=4, hop=9.4, wmin=4, wmax=47, wT=360, gv=.92, nmax=3, ath=.65, aw=16, ae=.9, et=2.6, avq=150, vq=50, aq=11, au=1450, aa=2100, hpred=.93, freeze=.017, calm=.01, tv=.0195, isg=1.0, rest=0, room=8, jump=2, dw=.055, df=.215, soft=.5)
RANGE = dict(A=(.4, 3), f=(2.6, 5), land=(-40, 60), kp=(.1, 1.2), kv=(.02, .4), ki=(0, .12), aim=(-1, 4.5), hop=(4, 14), wmin=(0, 16), wmax=(28, 60), wT=(110, 500), gv=(.3, 1.1), ath=(.2, 3), aw=(3, 60), ae=(.3, 10), et=(-1, 6), avq=(8, 400), vq=(-120, 160), aq=(2, 40), au=(100, 4000), aa=(700, 40000), hpred=(.2, 1.6), freeze=(.012, .06), tv=(0, .04), rest=(0, 1.2), dw=(.01, .12), df=(.05, .45), soft=(.1, 1))
LIB = None


def library():
    global LIB
    if LIB is None:
        import hashlib
        out = HERE / "runs" / f"rhythm_{hashlib.sha1((SRC + (HERE / 'rhythm.c').read_text()).encode()).hexdigest()[:10]}.so"
        if not out.exists():
            subprocess.run(["clang", "-O3", "-ffast-math", "-fno-finite-math-only", "-mcpu=native", "-shared", "-fPIC", "-o", str(out), str(HERE / "tune_rhythm.c")], check=True)
        LIB = C.CDLL(str(out)); LIB.many.argtypes = [dp, C.c_int, C.c_ulonglong, dp]; LIB.one.argtypes = [dp, C.c_ulonglong, dp, dp, C.c_int]
    return LIB


def pack(k):
    P = np.zeros(len(NAMES) + 2)
    for a, b in (WORLD | PLAY | k).items():
        P[K[a]] = b
    return P


def run(n=1650, seed=1, **k):
    L, P = library(), pack(k); m = max(1, n // CORES); O = np.zeros((CORES * m, 5))
    with ThreadPoolExecutor(CORES) as pool:
        list(pool.map(lambda i: L.many(P.ctypes.data_as(dp), m, seed + i * m, O[i * m:].ctypes.data_as(dp)), range(CORES)))
    return O


def show(name, O):
    h, why = O[:, 0], O[:, 1]; print(f"{name}: 10 in a row {np.mean(h >= 10):.0%}, 20: {np.mean(h >= 20):.0%}, middle row {np.median(h):.0f}, hops {np.median(O[:, 2]):.1f} cm | still going {np.mean(why == 0):.0%}, over the edge {np.mean(why == 1):.0%}, died away {np.mean(why == 2):.0%}, other {np.mean(why > 2):.0%}", flush=True)


def rows(n=300, hits=25, seed=1, **k):
    """hit by hit -> [array: s, x, y, hop, -, tilt, wanted, ms late, speed up, wanted, wrist, roll off]"""
    L, P, out = library(), pack(k), []
    for i in range(n):
        tr, o = np.zeros((hits, 12)), np.zeros(5); L.one(P.ctypes.data_as(dp), seed + i, o.ctypes.data_as(dp), tr.ctypes.data_as(dp), hits); out.append(tr[:int((tr[:, 0] > 0).sum())])
    return out


def off(name, T, a=1, b=99):
    A = np.concatenate([t[a:b] for t in T if len(t) > a]); q = lambda x: f"{np.median(x):+.1f} ({np.quantile(x, .16):+.1f} to {np.quantile(x, .84):+.1f})"
    print(f"{name}: tilt off {q(A[:, 5] - A[:, 6])} deg; {q(A[:, 7])} ms late; roll off {q(A[:, 11])}; lift {q(A[:, 8])}, wanted {q(A[:, 9])}; hop {q(A[:, 3])}; wrist {q(A[:, 10])}", flush=True)


def tune(kind, secs, out, start, extra, n=220, many=28):
    drop = dict(still=("A", "f", "land"), swing=("land",)).get(kind, ()); keys = [k for k in RANGE if k not in drop and k not in extra]; lo, hi = (np.array([RANGE[k][i] for k in keys]) for i in (0, 1)); g = np.random.default_rng(int(time.time())); fix = COMES[kind] | extra
    m = np.clip((np.array([(PLAY | start)[k] for k in keys]) - lo) / (hi - lo), 0, 1); sd = np.full(len(keys), .09); t0, turn = time.time(), 0

    def score(x, seed):
        h = run(n, seed, **(fix | dict(zip(keys, lo + np.clip(x, 0, 1) * (hi - lo)))))[:, 0]; return np.mean(h >= 10) + .3 * np.mean(h >= 20) + .02 * np.mean(np.minimum(h, 10))
    while time.time() - t0 < secs:
        X = np.clip(m + sd * g.standard_normal((many, len(keys))), 0, 1); X[0] = m; F = np.array([score(x, 1 + 1000 * turn) for x in X]); best = np.argsort(-F)[:many // 4]; m = .75 * X[best].mean(0) + .25 * m; sd = np.maximum(.7 * X[best].std(0) + .3 * sd, .025); turn += 1
        Path(out).write_text(json.dumps(start | dict(zip(keys, (lo + m * (hi - lo)).round(4).tolist())) | extra))
    k = json.loads(Path(out).read_text()); show(f"{kind} after {turn} rounds, on new balls", run(4400, 900001, **(COMES[kind] | k)))


ERRORS = dict(ball_seen_exactly=dict(ex=0, ev=0, evz=0, fx=0, fv=0, fvz=0, camj=0), no_kick=dict(kick=0), even_bounce=dict(en=0), lean_known=dict(lean=0), flat=dict(dome=0), hand_known=dict(estk=0), hand_as_fitted=dict(spread=0, slip=0), hand_that_slips=dict(spread=0, slip=1), wrist_zero_known=dict(home=0), on_time=dict(lsd=0), far_off_time=dict(lsd=60), careful_drop=dict(off=.5, d0=9, d1=10), higher_drop=dict(d0=14, d1=17), livelier=dict(e0=.71, e1=.76), duller=dict(e0=.60, e1=.64), less_for_a_faster_ball=dict(dull=.0025, dull1=.0025), wrist_at_32=dict(stiff=1), wrist_at_48=dict(stiff=1.5), roll_at_32=dict(sroll=2), tick_10=dict(tick=.01))

if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if "=" not in x]; extra = {k: float(v) for k, v in (x.split("=") for x in sys.argv[1:] if "=" in x)}
    if a[:1] == ["try"]:
        kind = a[1] if len(a) > 1 else "beat"; show(kind, run(int(a[2]) if len(a) > 2 else 3300, 500001, **(COMES[kind] | extra)))
    elif a[:1] == ["tune"]:
        tune(a[1], float(a[2]), a[3], json.loads(Path(a[4]).read_text()) if len(a) > 4 else {}, extra)
    elif a[:1] == ["errors"]:
        k = COMES[a[1]] | extra; show(a[1], run(1650, **k)); [show("  " + n, run(1650, **(k | z))) for n, z in ERRORS.items()]; show("  all known", run(1650, **(k | KNOWN)))
    else:
        sys.exit(__doc__)
