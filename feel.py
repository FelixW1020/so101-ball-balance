"""Balances the ball by feel: no pass mark, no calibration run, no tries to count. It watches the ball and tilts against it until you stop it.

    source ~/so101/config.sh
    $PY feel.py --i-may-move-the-arm [--minutes 3] [--soft 1.0]      # --soft .7 gentler, 1.3 sharper. Ctrl-C at any time: level, holding

It steers from the moment it sees the ball, hand or no hand: the first version waited for the hand to be gone, and by then the ball had rolled off
(27 Dec 2026, about 35 times). Every roll teaches it which way the paddle leans, and it keeps that when the ball falls. A ball that lies still
under a hand teaches it nothing. "Feel" means the camera: the ball weighs 3 g, far less than the motors' own friction.
`balance.py go` is the careful version, with a clock and a pass mark.
"""
from __future__ import annotations

import json
import signal
import sys
import time
from collections import deque
from dataclasses import replace

import numpy as np

sys.dont_write_bytecode = True
import balance as B  # noqa: E402
import see  # noqa: E402
import sim  # noqa: E402
from control import Balancer  # noqa: E402

DRIFT, STEEP = 5.0, 14.0                 # deg: how far its idea of the lean may wander from the first guess; steepest tilt from the arm's level


def feel(world, pad, lean, seconds, soft=1.0, delay=.046, say=print, loop=None, notes=None):
    """-> a list of how long the ball stayed each time with no hand in the picture, s"""
    g = sim.load(); first = np.array(lean, float); b = Balancer(replace(g, spring=g.spring * soft, cam_delay=delay, max_lean=12.0, max_tilt=STEEP), lean=first); learn = b.g["lean"].copy()
    L = loop or B.Loop(world); last = deque(maxlen=4); stays = []; seen = since = None; clear = 0

    def over():
        nonlocal since
        if since is not None and seen - since > .5:
            stays.append(seen - since); say(f"the ball stayed {stays[-1]:.1f} s by itself; the paddle leans {b.b[0].round(1)} deg")
        since = None

    def decide(k, t, tilt, pic):
        nonlocal seen, since, clear
        x, ok, age = None, False, 0.0
        if pic:
            clear = clear + 1 if world.eye.skin < B.SKIN else 0; y, off = pad.place(pic[2]) if pic[2] else (None, 99)
            if y is not None and off < 9 and np.linalg.norm(y) < 10:
                x, ok, age, seen = y, True, world.now() - pic[1], t
                if last and pic[1] - last[-1][0] > .3:
                    last.clear()
                last.append((pic[1], *x)); a = np.array(last); v = np.linalg.norm(a[-1, 1:] - a[0, 1:]) / max(a[-1, 0] - a[0, 0], 1e-3) if len(a) > 2 else 0.0
                b.g["lean"] = learn * (clear >= 3 or v > 3)                                 # held still by a finger: nothing to learn
                since = t if clear >= 3 and since is None else since
                if clear == 0:
                    over()
            if notes is not None:
                notes.append((t, world.eye.skin, *b.b[0], *(x if ok else (np.nan, np.nan))))
        if seen is not None and t - seen > .4:
            over()
        while b.k < k - 1:                                                                  # a tick was missed: the joints were about here
            b.k += 1; b.past[:, b.k % b.past.shape[1]] = tilt
        out = b.tick(tilt[None], None if x is None else x[None], [ok], None, age)[0]; b.b = np.clip(b.b, first - DRIFT, first + DRIFT); return out
    L.run(decide, seconds); over(); return stays


def glance(world, wait=180):
    """Where the paddle lies in the jaws and how it leans, from one look at its empty red side. Says what is in the way and waits."""
    d = json.loads((B.HERE / "shape.json").read_text()); sh = see.Shape(*(d[k] for k in ("f", "a", "b", "e"))); t = time.time(); told = t - 15; good = 0
    while time.time() - t < wait:
        img, skin, ball = world.eye.img.copy(), world.eye.skin, world.eye.out[2]; c = see.outline(img)
        why = "Hands and ball away for a moment." if skin >= B.SKIN or ball else "Too much light on the paddle. Please switch off the extra lamps." if c is None else None
        if why is None:
            x, off = min((sh.fit(c, p) for p in (d["pose"], (17, -1, 5, -1.6, 18.5, -6), (21, -2, 5, -2, 17, -8))), key=lambda r: r[1]); good = good + 1 if off < .8 else 0; why = "I cannot see the edge of the paddle clearly."
            if good >= 3:                                        # three looks in a row: a lamp may just be going out
                pad = sh.paddle(x); lean = np.array(d["lean"]) + see.lean_change(sh.paddle(d["pose"]), pad)
                print(f"the paddle leans about {lean[0]:+.1f} deg forward, {lean[1]:+.1f} deg to the arm's left")
                if np.abs(lean).max() > 7:
                    raise B.Stop("that is too much to make up for: straighten the paddle in the jaws")
                return pad, lean
        else:
            good = 0
        if time.time() - told > 20:
            world.speak(why); print(why); told = time.time()
        time.sleep(.2)
    raise B.Stop("the empty paddle was not seen clearly")


def main():
    a = sys.argv[1:]; opt = lambda k, d: float(a[a.index(k) + 1]) if k in a else d
    if "--i-may-move-the-arm" not in a:
        sys.exit(__doc__)
    soft, minutes = float(np.clip(opt("--soft", 1.0), .4, 1.6)), min(opt("--minutes", 3.0), 10.0)
    for sig in (signal.SIGINT, signal.SIGTERM):              # started in the background, Python would not hear a Ctrl-C
        signal.signal(sig, signal.default_int_handler)
    folder = B.HERE / "runs" / f"{time.strftime('%m%d_%H%M%S')}_feel"; folder.mkdir(parents=True); world = L = None; notes = []
    try:
        world = B.Real("orange", folder); world.give = 10.0; world.eye.red = True; pad, lean = glance(world); world.eye.box = pad.box(); L = B.Loop(world)
        world.speak("Ready. Put the ball on."); stays = feel(world, pad, lean, 60 * minutes, soft, B.facts()["cam_delay"], loop=L, notes=notes)
        print(f"{len(stays)} times on the paddle, longest {max(stays, default=0):.1f} s")
    except (B.Stop, KeyboardInterrupt, ValueError, RuntimeError, OSError) as e:
        print(f"\nstopped: {e or 'by hand'}. " + ("The paddle goes level and the arm holds." if world else "The arm holds where it is."))
    finally:
        if L:
            np.savez(folder / "log.npz", log=np.array(L.log), notes=np.array(notes))
        if world:
            world.close(); print("films and log in", folder, "\nThe arm is still holding and warming up. When you stop playing: $PY rig.py rest --i-may-move-the-arm")


if __name__ == "__main__":
    main()
