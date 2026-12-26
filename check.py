"""The whole chain without the arm: drawn pictures -> ball finder -> controller -> sticking wrist -> rolling ball, through balance.py's own loop.

    for p in measure paddle tilt keep faults; do $PY check.py $p & done; wait      # five independent parts, side by side
    $PY check.py                                                                   # or one after the other
"""
import sys

import numpy as np

sys.dont_write_bytecode = True
import balance as B  # noqa: E402
import see  # noqa: E402

fails = []


def must(name, ok, note=""):
    print(("ok   " if ok else "FAIL ") + name + (f"  ({note})" if note else ""), flush=True); fails.extend([] if ok else [name])


def put_down(w, at=(.8, -.6), after=.3):
    """a hand holds the ball near the middle until the arm beeps, then lets go"""
    w.x = np.array(at, float); w.hand = lambda t: np.array(at, float); w.beep = lambda name="Tink": setattr(w, "hand", None) if name == "Tink" else None


quiet = lambda *a: None
DELAY, PAD = B.Pretend.LATE + .004, see.pretend_paddle()          # as `measure` and `calibrate` would find them


def measure():
    w = B.Pretend("orange", None, look=False); m = B.measure(w, print)
    must("camera delay found", abs(m["cam_delay"] - w.LATE) < .012, f"{m['cam_delay']:.3f} s, true {w.LATE}")
    must("friction found", all(abs(j["rub"] - r) < .15 for j, r in zip(m["joints"], w.p["rub"])), f"{[j['rub'] for j in m['joints']]}, true {w.p['rub'].round(2)}")


def paddle():
    w = B.Pretend("orange", None); r = lambda t: 7.1 if t < 12 else 7.1 * abs(np.cos(t)); w.hand = lambda t: r(t) * np.array([np.cos(2 * t), np.sin(2 * t)])
    pad, f = see.calibrate(B.roll_by_hand(w)); xy = np.array([[0, 0], [5, 0], [0, 5], [-5, -3]]); e = np.array([pad.place(w.pad.pixel(x))[0] - x for x in xy])
    must("paddle found from the rolled ball", np.abs(e).max() < .6, f"worst {np.abs(e).max():.2f} cm; {f}")


def tilt():
    lean = (.9, -.7); w = B.Pretend("orange", None, lean=lean); put_down(w)


    def again(name="Tink"):                                 # the ball is put back for the second half
        if name == "Tink":
            w.hand = None
        else:
            w.x = np.array([.5, .5]); w.hand = lambda t: np.array([.5, .5])


    w.beep = again; ok, G, found = B.tilt_test(w, PAD, DELAY, np.zeros(2)); must("tilt test passes on a good arm", ok); must("lean found", np.abs(found - lean).max() < .5, f"{found.round(2)}, true {lean}")
    w = B.Pretend("orange", None, flip=True, lean=lean); w.beep = again; put = put_down(w); w.beep = again
    try:
        ok = B.tilt_test(w, PAD, DELAY, np.zeros(2), quiet)[0]
    except B.Stop:
        ok = False
    must("tilt test refuses an arm that tilts the wrong way", not ok)


def keep():
    kept, rms = [], []
    for seed in range(8):
        w = B.Pretend("orange", None, seed=seed); put_down(w, at=np.random.default_rng(seed).uniform(-1.8, 1.8, 2)); s, k, e, *_ = B.go(w, PAD, DELAY, np.zeros(2), 20, say=quiet); kept.append(k); rms.append(e)
    must("ball kept 20 s on 8 different arms", all(kept), f"{sum(kept)} of 8, {np.median(rms):.2f} cm from the middle")
    w = B.Pretend("orange", None, seed=3); put_down(w); s, k, e, *_ = B.go(w, PAD, DELAY, np.zeros(2), 25, circle=3.0, say=quiet); must("circle of 3 cm", k, f"{e:.2f} cm off the circle")


def faults():
    w = B.Pretend("orange", None, flip=True); put_down(w); s, k, *_ = B.go(w, PAD, DELAY, np.zeros(2), 10, say=quiet); must("a dropped ball is noticed", not k and s < 5, f"after {s:.1f} s"); must("goals stayed within the limit", np.abs(np.array([g for _, g in w.goals])).max() <= B.MOST + .1)
    w = B.Pretend("orange", None); put_down(w); w.tilt = lambda: np.array([12.0, 0.0])
    try:
        B.go(w, PAD, DELAY, np.zeros(2), 10, say=quiet); ok = False
    except B.Stop as e:
        ok = "follow" in str(e)
    must("a blocked wrist stops the run", ok)


for part in sys.argv[1:] or ("measure", "paddle", "tilt", "keep", "faults"):
    globals()[part]()
print("\n" + ("ALL OK" if not fails else f"{len(fails)} FAILED: {fails}")); sys.exit(bool(fails))
