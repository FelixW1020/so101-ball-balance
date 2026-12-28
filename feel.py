"""Balances the ball by feel: no pass mark, no calibration run, no tries to count. It watches the ball and tilts against it until you stop it.

    source ~/so101/config.sh
    $PY feel.py --i-may-move-the-arm [--minutes 3] [--soft 1.0]      # --soft .7 gentler, 1.3 sharper. Ctrl-C at any time: level, holding
    $PY feel.py --i-may-move-the-arm --show [circle,eight] [--size .8]      # rolls the ball along figures (show.py) once it has lain steady for 6 s; a hand near it: back to the middle

Small, calm tilts: a quick one lifts the paddle, whose middle is 22 cm out from the wrist, and throws the ball. A ball still in the hand, over the
paddle, is left alone; from the moment it lies on the red it is steered, hand or no hand: the first version waited for the hand to be gone, and by then the ball had rolled off
(27 Dec 2026, about 35 times). Every roll teaches it which way the paddle leans, and it keeps that when the ball falls. A ball that lies still
under a hand teaches it nothing. "Feel" means the camera: the ball weighs 3 g, far less than the motors' own friction.
`balance.py go` is the careful version, with a clock and a pass mark.
"""
from __future__ import annotations

import json
import signal
import subprocess
import sys
import time
from collections import deque
from dataclasses import replace

import numpy as np

sys.dont_write_bytecode = True
import balance as B  # noqa: E402
import see  # noqa: E402
import show as show_  # noqa: E402
import sim  # noqa: E402
from control import Balancer  # noqa: E402

CALM = dict(spring=2.9, damp=.73, see=14.5, lean=1.9, lead=.05, part=.08, rest=1.4, max_push=10.0, max_rate=50.0, carry=11.0)      # tuned on the joints as they answered on 27 Dec 2026, 18:57 (they overshoot), with a hand carrying the ball in
SETTLED = dict(spring=3.9, damp=.85, see=12.0, lean=.35)      # from 3 to 5 s after the ball came it changes over to these. Firm, but slow to learn: the ball sticks to the rubber, and a quick learner takes that for another lean until the ball shoots off (27 Dec 2026, 20:03)
STEADY, WAITS = 6.0, 1.8                 # --show: s alone on the paddle before the first figure; cm behind the target from which the figure waits for the ball
NEAR_HAND = 2.0                          # deg: the most it pushes the ball while a hand is in the picture. What it has learned of the lean comes on top
DRIFT, STEEP, LIES = 5.0, 24.0, .6                 # deg: how far its idea of the lean may wander from the first guess; steepest tilt from the arm's level (only a last stop: max_push is the limit, counted from the lean, which was 12 deg on 27 Dec 2026 and left no room under 19); cm over the red under which the ball lies on it


def feel(world, pad, lean, seconds, soft=1.0, delay=.046, say=print, loop=None, notes=None, show=None):
    """-> a list of how long the ball stayed each time with no hand in the picture, s"""
    g = replace(sim.load(), **CALM); first = np.array(lean, float); b = Balancer(replace(g, spring=g.spring * soft, cam_delay=delay, max_lean=99.0, max_tilt=STEEP), lean=first); learn = b.g["lean"].copy(); came = None
    L = loop or B.Loop(world, STEEP); last = deque(maxlen=4); stays = []; seen = since = None; clear = low = 0
    clock = much = before = 0.0; calm = None; figure = None; err = 0.0; aim = (np.zeros(2),) * 3

    def over():
        nonlocal since
        if since is not None and seen - since > .5:
            stays.append(seen - since); say(f"the ball stayed {stays[-1]:.1f} s by itself; the paddle leans {b.b[0].round(1)} deg")
        since = None

    def decide(k, t, tilt, pic):
        nonlocal seen, since, clear, low, learn, came, clock, much, before, calm, figure, err, aim
        came = None if seen is None or t - seen > .4 else t if came is None else came
        for key, later in SETTLED.items():                                                    # `learn` is the rate of learning the lean; the pictures below switch it on and off
            now = np.full((1, 1), (CALM[key] + (later - CALM[key]) * np.clip((t - came - 3) / 2 if came is not None else 0, 0, 1)) * (soft if key == "spring" else 1))
            if key == "lean":
                learn = now
            else:
                b.g[key] = now
        b.g["max_rate"] = np.full((1, 1), min(CALM["max_rate"], 8 + 20 * t))                  # starts slowly: the way to level may be 10 deg
        x, ok, age = None, False, 0.0
        if pic:
            clear = clear + 1 if world.eye.skin < B.SKIN else 0; b.hand[:] = clear == 0; b.g["max_push"] = np.full((1, 1), NEAR_HAND if clear == 0 else CALM["max_push"]); y, off = pad.place(pic[2]) if pic[2] else (None, 99)
            up = see.height(pad, pic[2]) if y is not None else 9.0; near = y is not None and off < 9 and np.linalg.norm(y) < 10
            low = (low + 1 if up < LIES else low if low >= 3 and up < 2 else 0) if near else (low if seen is not None and t - seen < .3 else 0)       # 3 pictures on the red; then it may hop a little
            if near and low >= 3:
                x, ok, age, seen = y, True, world.now() - pic[1], t
                if last and pic[1] - last[-1][0] > .3:
                    last.clear()
                last.append((pic[1], *x)); a = np.array(last); v = np.linalg.norm(a[-1, 1:] - a[0, 1:]) / max(a[-1, 0] - a[0, 0], 1e-3) if len(a) > 2 else 0.0
                b.g["lean"] = learn * (clear >= 3 or v > 3)                                 # held still by a finger: nothing to learn
                since = t if clear >= 3 and since is None else since
                if clear == 0:
                    over()
            if notes is not None:
                notes.append((t, world.eye.skin, *b.b[0], *(x if ok else (np.nan, np.nan)), *aim[0], much))
        if show:                                                                            # the middle of the paddle is not the target any more, but a point that wanders
            dt, before = t - before, t; calm = None if came is None or clear < 3 else t if calm is None else calm; on = calm is not None and t - calm > STEADY
            much = float(np.clip(much + (dt if on else -dt) / 1.5, 0, 1)); clock = 0.0 if much == 0 else clock
            if ok:
                err = np.linalg.norm(x - aim[0])
            rate = float(np.clip(1 - (err - WAITS) / 1.5, 0, 1)) if on else 0.0; clock += dt * rate                                                  # a ball that falls behind is waited for
            q, dq, ddq = show.target(clock); h = much * much * (3 - 2 * much); aim = (h * q, h * rate * dq, h * rate ** 2 * ddq)
            if on and (name := show.name(clock)) != figure:
                figure = name; name and say(f"{t:.0f} s: {name}")
        if seen is not None and t - seen > .4:
            over()
        while b.k < k - 1:                                                                  # a tick was missed: the joints were about here
            b.k += 1; b.past[:, b.k % b.past.shape[1]] = tilt
        out = b.tick(tilt[None], None if x is None else x[None], [ok], aim if show else None, age)[0]; b.b = np.clip(b.b, first - DRIFT, first + DRIFT); return out
    L.run(decide, seconds); over(); return stays


def deep(tilt):
    """The paddle's lean against the fingers from the depth camera on the tripod (paddle against table, less the joints' own tilt), or None when it did not see it well."""
    try:
        r = subprocess.run(["uv", "run", "--no-project", "--with", "pyusb", "--with", "numpy", "python", str(B.HERE / "depth.py"), "--slope"], capture_output=True, text=True, timeout=15); d = json.loads(r.stdout.strip().splitlines()[-1])
    except (OSError, ValueError, IndexError, subprocess.TimeoutExpired) as e:
        print("no depth picture:", type(e).__name__); return None
    if d["points"] < 7000 or d["rough_mm"] > 1.5 or d["table_rough_mm"] > 2.5:
        print("the depth camera did not see the paddle well:", d); return None
    return np.array(d["slope"]) - tilt


def glance(world, wait=180):
    """Where the paddle lies in the jaws and how it leans, from one look at its empty red side. Says what is in the way and waits."""
    d = json.loads((B.HERE / "shape.json").read_text()); sh = see.Shape(*(d[k] for k in ("f", "a", "b", "e"))); t = time.time(); told = t - 8; good = 0; hand = see.Hand(); why = None
    while time.time() - t < wait:
        img, ball = world.eye.img.copy(), world.eye.out[2]; skin = hand(time.time(), img); c = see.outline(img)
        if skin is None:                                             # 2.5 s to learn what in the room only looks like a hand
            time.sleep(.2); continue
        why = "Hands and ball away for a moment." if skin >= 700 or ball else "Too much light on the paddle. Please switch off the extra lamps." if c is None else None
        if why is None:
            x, off = min((sh.fit(c, p) for p in (d["pose"], (17, -1, 3.8, -1.6, 14.3, -6), (21, -2, 3.8, -2.1, 13.1, -8))), key=lambda r: r[1]); good = good + 1 if off < .8 else 0; why = "I cannot see the edge of the paddle clearly."
            if good >= 3:                                        # three looks in a row: a lamp may just be going out
                pad = sh.paddle(x); lean = np.array(d["lean"]) + see.lean_change(sh.paddle(d["pose"]), pad)
                print(f"the paddle leans about {lean[0]:+.1f} deg forward, {lean[1]:+.1f} deg to the arm's left")
                seen = deep(world.tilt() if hasattr(world, "tilt") else np.zeros(2))
                if seen is not None:
                    print(f"the depth camera says {seen[0]:+.1f} deg forward, {seen[1]:+.1f} deg to the left: " + ("used" if np.abs(seen - lean).max() < 5 else "too far from the picture's, not used")); lean = seen if np.abs(seen - lean).max() < 5 else lean
                if np.abs(lean).max() > 15:
                    raise B.Stop("that is too much to make up for: straighten the paddle in the jaws")
                return pad, lean
        else:
            good = 0
        if time.time() - told > 20:
            world.speak(why); print(why); told = time.time()
        time.sleep(.2)
    raise B.Stop(f"the empty paddle was not seen clearly. Last reason: {why}")


def main():
    a = sys.argv[1:]; opt = lambda k, d: float(a[a.index(k) + 1]) if k in a else d
    if "--i-may-move-the-arm" not in a:
        sys.exit(__doc__)
    soft, minutes = float(np.clip(opt("--soft", 1.0), .4, 1.6)), min(opt("--minutes", 3.0), 10.0)
    names = a[a.index("--show") + 1] if "--show" in a and len(a) > a.index("--show") + 1 and not a[a.index("--show") + 1].startswith("--") else ",".join(show_.FIGURES)
    if bad := set(names.split(",")) - set(show_.FIGURES):
        sys.exit(f"no such figure: {', '.join(bad)}. There are: {', '.join(show_.FIGURES)}")
    figures = show_.Show(names.split(","), float(np.clip(opt("--size", 1.0), .3, 1.3))) if "--show" in a else None
    for sig in (signal.SIGINT, signal.SIGTERM):              # started in the background, Python would not hear a Ctrl-C
        signal.signal(sig, signal.default_int_handler)
    folder = B.HERE / "runs" / f"{time.strftime('%m%d_%H%M%S')}_feel"; folder.mkdir(parents=True); world = L = None; notes = []
    try:
        world = B.Real("orange", folder); world.give = 10.0; world.eye.red = True; pad, lean = glance(world); world.eye.box = pad.box(); L = B.Loop(world, STEEP)
        world.speak("Ready. Put the ball on."); stays = feel(world, pad, lean, 60 * minutes, soft, B.facts()["cam_delay"], loop=L, notes=notes, show=figures)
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
