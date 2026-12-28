"""Balances the ball by feel: no pass mark, no calibration run, no tries to count. It watches the ball and tilts against it until you stop it.

    source ~/so101/config.sh
    $PY feel.py --i-may-move-the-arm [--minutes 3] [--soft 1.0]      # --soft .7 gentler, 1.3 sharper. Ctrl-C at any time: level, holding

One rule, worked out anew for every picture (30 a second):

    tilt = -(PULL x where the ball is  +  BRAKE x how fast it rolls) - what "level" feels like

A ball that keeps drifting the same way slowly changes its idea of level. While a hand is in the picture it only brakes and learns nothing.
If the ball falls off, put it back: it goes on by itself. "Feel" means the camera: the ball weighs 3 g, far less than the motors' own friction.
`balance.py go` is the careful version, with a model of the delays, a clock and a pass mark.
"""
from __future__ import annotations

import json
import signal
import sys
import time
from collections import deque

import numpy as np

sys.dont_write_bytecode = True
import balance as B  # noqa: E402
import see  # noqa: E402
import sim  # noqa: E402
from control import Balancer  # noqa: E402

PULL, BRAKE, LEARN = .75, .42, .35       # deg per cm; deg per cm/s; deg/s per cm
MOST, DRIFT = 8.0, 3.0                   # deg: steepest tilt from its own level; how far its idea of level may wander from the first guess


def feel(world, pad, lean, seconds, soft=1.0, say=print, loop=None):
    """-> a list of how long the ball stayed each time, s (hand away)"""
    first = np.array(lean, float); level = first.copy(); L = loop or B.Loop(world); b = Balancer(sim.load(), lean=0.0); last = deque(maxlen=5); stays = []
    want = -level; seen = since = None; kept = level.copy(); clear = 0

    def over(t):
        nonlocal since, level, kept
        if since is not None and seen - since > .5:
            stays.append(seen - since); say(f"the ball stayed {stays[-1]:.1f} s; level feels like {level.round(1)} deg")
        kept = level.copy() if since is not None and seen - since > 5 else kept; level = kept.copy(); since = None      # a short stay taught it nothing worth keeping

    def decide(k, t, tilt, pic):
        nonlocal want, seen, since, level, clear
        if pic:
            x, off = pad.place(pic[2]) if pic[2] else (None, 99)
            clear = clear + 1 if world.eye.skin < B.SKIN else 0
            if x is not None and off < 9 and np.linalg.norm(x) < 10:
                if last and pic[1] - last[-1][0] > .3:
                    last.clear()
                dt = min(pic[1] - last[-1][0], .1) if last else 0.0; last.append((pic[1], *x)); seen = t; a = np.array(last)
                v = np.polyfit(a[:, 0] - a[-1, 0], a[:, 1:], 1)[0] if len(a) > 2 else np.zeros(2)
                if clear >= 3 and since is None:
                    since = t
                if clear == 0 and since is not None:
                    over(t)
                grow = 0.0 if since is None else min(1.0, (t - since) / .4)                # takes hold softly when the hand goes
                if since is not None:
                    level = np.clip(level + LEARN * soft * x * dt * grow, first - DRIFT, first + DRIFT)
                w = -soft * (PULL * soft * x * grow + BRAKE * v); want = w * min(1.0, MOST / max(np.linalg.norm(w), 1e-9)) - level
        if seen is None or t - seen > .4:
            if since is not None:
                over(t)
            want = -level
        b.want = b.want + np.clip(want - b.want, -.9, .9)                                   # at most 90 deg/s
        return b.push(tilt[None])[0]
    L.run(decide, seconds)
    if since is not None:
        over(seconds)
    return stays


def glance(world, wait=180):
    """Where the paddle lies in the jaws and how it leans, from one look at its empty red side. Says what is in the way and waits."""
    d = json.loads((B.HERE / "shape.json").read_text()); sh = see.Shape(*(d[k] for k in ("f", "a", "b", "e"))); t = time.time(); told = t - 15; good = 0
    while time.time() - t < wait:
        img, skin, ball = world.eye.img.copy(), world.eye.skin, world.eye.out[2]; c = see.outline(img)
        why = "Hands and ball away for a moment." if skin >= B.SKIN or ball else "Too much light on the paddle. Please switch off the extra lamps." if c is None else None
        if why is None:
            x, off = sh.fit(c, d["pose"]); good = good + 1 if off < .8 else 0; why = "I cannot see the edge of the paddle clearly."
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
    folder = B.HERE / "runs" / f"{time.strftime('%m%d_%H%M%S')}_feel"; folder.mkdir(parents=True); world = L = None
    try:
        world = B.Real("orange", folder); world.give = 10.0; world.eye.red = True; pad, lean = glance(world); world.eye.box = pad.box(); L = B.Loop(world)
        world.speak("Ready. Put the ball on."); stays = feel(world, pad, lean, 60 * minutes, soft, loop=L)
        print(f"{len(stays)} times on the paddle, longest {max(stays, default=0):.1f} s")
    except (B.Stop, KeyboardInterrupt, ValueError, RuntimeError, OSError) as e:
        print(f"\nstopped: {e or 'by hand'}. " + ("The paddle goes level and the arm holds." if world else "The arm holds where it is."))
    finally:
        if L:
            np.savez(folder / "log.npz", log=np.array(L.log))
        if world:
            world.close(); print("films and log in", folder, "\nThe arm is still holding and warming up. When you stop playing: $PY rig.py rest --i-may-move-the-arm")


if __name__ == "__main__":
    main()
