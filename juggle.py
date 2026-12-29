"""Bounces the ball on the paddle, on the real arm, in careful steps. Do them in this order and look at the result of each:

    source ~/so101/config.sh
    $PY juggle.py swing --i-may-move-the-arm      # no ball: twelve strokes, from 10 to 25 cm/s. Does the wrist do what it is told, does the paddle stay put?
    $PY juggle.py flick --i-may-move-the-arm      # no ball: quick 5 deg tilts, first with the motors' limit, then without. It showed how late the wrist is; lifting the limit changed nothing
    $PY juggle.py air   --i-may-move-the-arm      # no ball: the arm moves, the ball is made up and bounces off the paddle as it really moves. --e .81: on a livelier paddle
    $PY juggle.py stiff --i-may-move-the-arm      # no ball: small quick tilts with the wrist motor as stiff as always (32), at 48 and at 64. How quickly does it follow then, does it tremble?
    $PY juggle.py expose --i-may-move-the-arm     # the arm holds still, you hold the ball three fingers above the paddle for 15 s: how short may the camera's shutter be? `go` then uses what it chose
    $PY juggle.py tilt  --i-may-move-the-arm      # drop the ball: no strokes, the paddle only tilts to keep it in the middle
    $PY juggle.py one   --i-may-move-the-arm      # drop the ball: one stroke, then the paddle goes level
    $PY juggle.py three --i-may-move-the-arm      # three strokes
    $PY juggle.py go    --i-may-move-the-arm      # until it falls
    --way beat | swing | still  (with air or go)  # the way of 28 Dec 2026 (rhythm.py): the paddle swings in the hand's own rhythm and the ball is met in step with it
                      beat: it swings already, and ticks say when to let go: tick, tick, tick, TOCK. Ball 8 to 11 cm up, let go on the high one
                      swing: it swings, no ticks: let go when you like, 10 to 14 cm up.      still: it waits still: about 20 cm up, a spread hand
                      First `air --way beat` (no ball), then hand.py on that round: does the hand move as believed? Always with --stiff 64
    options: [--seconds 60] [--height 6.5] [--e .68] (how bouncy, from drops.py) [--quick-wrist] (see quick()) [--old] (without looking ahead) [--shutter 5 60 | --shutter auto] (ms, gain; else what `expose` chose) [--stiff 64] (the wrist motor's stiffness for this round; put back to 32 afterwards)
    $PY juggle.py test                            # on a pretend arm
    $PY juggle.py runs/<folder>                   # the numbers of a round again

bounce.py decides; this only connects it to the arm, the camera and the microphone, and writes everything down. All of balance.py's stops hold (heat, a
wrist that does not follow, an arm that is pushed). The ball: held still over the middle, 8 to 10 cm up, let go, hand away at once.
"""
from __future__ import annotations

import json
import signal
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
import balance as B  # noqa: E402
import exposure  # noqa: E402
import see  # noqa: E402
import wrist_model as WM  # noqa: E402
from bounce import D, FLEX, G, ROLL, Bouncer, stroke  # noqa: E402

STEPS = dict(tilt=dict(tilt_only=True), one=dict(strokes=1), three=dict(strokes=3), go={}, air={})
REAL = dict(flex=(37.0, 1.19, .25, -1.4), roll=(70.0, 1.95, .47, .4), quick=False, lead=.048, trust=True, freeze=.02, max_tilt=4.0, room=1.0)      # room: the depth camera's lean was right to .6 deg, what was learned from one ball to the next went up to 6 deg wrong. the wrist as the quick tilts showed it, 27 Dec 2026: nothing happens for 30 to 55 ms after a new goal. trust: the first stroke does not wait for a picture that proves a bounce
PLANNED = REAL | dict(servo="ahead", margin=0.0, dull=.002, lead=.012, e0=.66, plan=dict(aim=2.5, doubt=.3))      # wrist and ball planned together, four hits ahead (ahead.py), the ball 2.5 cm beyond the middle, where the same turn lifts more; the paddle gives back less of a faster ball. `--old`: without
SIGHT = dict(mid=.68, row=.057, wide=.63, rs=-.10, hs=.043, rx=.85, ry=.028, rz=.16, qx=1.6, qzv=.063, qz0=3.6, zoff=.08, work=.6)      # the two ball rounds of 28 Dec 2026 put through the program again: with these the next picture is best foretold, also in the round they were not fitted on
WAYS = PLANNED | dict(servo="rhythm", e0=.765, dull=.0011, grip=.37, lean_sd=.7, late=.0016, margin=.009, sight=SIGHT | dict(slack=.25, heed=.45))                 # rhythm.json holds the rest, found by try_rhythm.py. work, grip, qx, slack, heed and the gains of `beat`: for a tilt that sends the ball only half as far as reckoned (28 Dec 2026, `weak` in try_bounce.py)
FALL, WAITS = .139, .9                                               # s a ball falls from 9.5 cm; s the ticks run before it begins
HEIGHT = 4.5                                                         # cm: low hops need the least from this wrist
SPEEDS = (10, 10, 10, 15, 15, 15, 20, 20, 20, 25, 25, 25)            # cm/s of the paddle's middle
EVERY, WIND = 1.3, .22                                               # s from stroke to stroke; s a stroke takes: the time between two hits at 6 cm


def swing(b, t, speed):
    """a stroke as for a ball, with none there: level at the end and `speed` upwards"""
    up, ta, lev = b.reach * D, t + b.ahead, b.level(); k = [b.at(i, ta) for i in (0, 1)]
    b.plan = [stroke(*k[0], lev[0], -speed / up, -b.ease / up, WIND), stroke(*k[1], lev[1], 0.0, 0.0, WIND)]; b.starts, b.ends, b.aim, b.used = ta, ta + WIND, (99.0, 99.0), None


class Air:
    """A ball that is not there. It falls on the paddle as the encoders show it, and the camera's pictures of it are made up, 46 ms late like real ones"""

    def __init__(self, pad, lean, e=.66, dull=.002, seed=1, high=9.0, first=3.0):
        self.pad, self.lean, self.e, self.dull, self.g = pad, np.array(lean, float), e, dull, np.random.default_rng(seed); n = np.cross(pad.fwd, pad.left); self.up = -n if n[1] > 0 else n; self.t = self.q = None; self.next = 0.0; self.shots = []; self.hits = 0; self.high = high; self.drop(first)

    def drop(self, at):
        self.X, self.V, self.from_ = np.array([*self.g.uniform(-1, 1, 2), self.high + self.g.uniform(-1, 1) * (self.high != 9.0)]), np.zeros(3), at

    def seen(self, t, q):
        """the ball until now, with the paddle at q (deg) -> a picture that arrives now, or None"""
        q = np.array(q, float); got = None
        if self.t is not None:
            n = max(1, round((t - self.t) / .001)); dt = (t - self.t) / n; v = (q - self.q) / (t - self.t); f0 = -self.lean[0]
            for i in range(n):
                now, p = self.t + (i + 1) * dt, self.q + v * (i + 1) * dt; P, R = (p + self.lean) * D
                if now > self.from_:
                    X = self.X = self.X + self.V * dt; self.V[2] -= G * dt; h = -22 * (p[0] - f0) * D - X[0] * P - X[1] * R
                    if X[2] < h and np.hypot(*X[:2]) < 7.2:
                        w = -(22 + X[0]) * v[0] * D; vr = w - self.V[2]; e = np.clip(self.e - self.dull * (vr - 100) + self.g.normal(0, .015), .3, .95); self.V[:2] = .6 * self.V[:2] + (1 + e - .5) * vr * np.array([P, R]); self.V[2] = w + e * vr; self.X[2] = h + 1e-3; self.hits += 1
                if now >= self.next:
                    self.next = max(self.next + 1 / 30, now); x = self.X; z0 = x[2] + 22 * (p[0] - f0) * D; C = self.pad.o + self.pad.fwd * (x[0] - z0 * P) + self.pad.left * (x[1] - z0 * R) + self.up * (z0 + x[0] * P + x[1] * R); uv = 320 + self.pad.f * C[0] / C[2], 180 + self.pad.f * C[1] / C[2], self.pad.f * 2 / C[2] * self.g.normal(1, .015); self.shots.append((now + .046, uv if uv[1] > 5 and x[2] > -8 else None))
        self.t, self.q = t, q
        while self.shots and self.shots[0][0] <= t:
            a, uv = self.shots.pop(0); got = (a, *map(float, uv)) if uv else None
        return got


def ways(kind):
    """what the Bouncer needs for `--way`: settings found on the pretend arm (but aimed at the middle of the rubber, which runs from -7.0 to +6.4 cm), and the hand as last seen in a film, if hand.py kept one"""
    import hand
    import rhythm
    k = rhythm.settings(kind); own = hand.current(); return WAYS | dict(start=kind, height=k["hop"], plan=k | dict(stiff=None) | (dict(aim=-.3) if kind == "beat" else {}) | (dict(hand=own) if own else {}))      # stiff=None: WM.FLEX already is what --stiff made it


class Timing:
    """Moves the swing so that a ball let go on the high tick lands on it. How late the loudspeaker and the person are is learned from where the balls land: quickly at first, then less; one badly timed ball later on moves it only a little.
    began: when the first high tick sounded, on the clock of `world.now`; every: s from one high tick to the next"""

    def __init__(self, b, began, every, seed=1):
        self.b, self.f, self.land, self.began, self.every, self.zero = b, b.how["f"], b.how.get("land", 0.0) / 360, began, every, None; self.sure, self.late, self.g = .055 ** 2, [], np.random.default_rng(seed)

    def begin(self, zero):
        """zero: when the loop's own clock began"""
        self.zero = zero; self.b.shift = self.began - zero + FALL - self.land / self.f

    def learn(self):
        """after a ball -> how many s off the beat it landed, or None"""
        off = self.b.off_beat
        if off is None:
            return None
        miss = ((off - self.land + .5) % 1 - .5) / self.f; miss = miss if not self.late else min(max(miss, -.04), .04); k = self.sure / (self.sure + .035 ** 2); self.b.shift += k * miss; self.sure = (1 - k) * self.sure + .012 ** 2; self.late.append(round(1000 * miss)); return miss

    def next(self, t):
        """when a person who tries lets go: the first high tick after t, give or take"""
        k = np.ceil((t + self.zero - self.began) / self.every); return self.began + k * self.every - self.zero + self.g.normal(.02, .035)


def hint(x, y, limit=2.5):
    """What to say about a ball that first met the paddle x cm forward and y cm to the arm's left of the middle, or None if that was good. On 28 Dec 2026, 15:14, balls within 2.5 cm made 11, 34, 14 and 27 hits, those further off mostly 1 or 2"""
    if not max(abs(x), abs(y)) > limit:
        return None
    return ("Closer to the arm." if x > 0 else "Farther from the arm.") if abs(x) >= abs(y) else "More to the arm's right." if y > 0 else "More to the arm's left."


def play(world, b, step, seconds, L, say=print, out=None, air=None, timing=None):
    """-> what happened: for `swing` the planned ends and speeds, otherwise one entry per ball"""
    out = [] if out is None else out; t0, notes = world.now(), []; over = None; heard = None; came = None; bell = bool(b.start == "swing" or b.start == "beat") and air is None; todo = list(SPEEDS) if step == "swing" else None; at = 2.5

    def decide(k, t, tilt, pic):
        nonlocal over, at, heard, bell, came
        if timing and timing.zero is None:
            timing.begin(L.t0)
            if air:
                air.from_ = timing.next(5.0)
        got = (pic[1] - t0, *map(float, pic[2])) if pic and pic[2] and todo is None else None
        got = (air.seen(b.past[-1][0], b.past[-1][1:]) if b.beat else None if b.servo == "rhythm" else air.seen(t, tilt)) if air else got      # the hidden play: the ball meets the hand, not what the encoders show
        goal = b.tick(t, tilt, got); s = b.state(); notes.append((t, *(got[:4] if got else (np.nan,) * 4), dict(wait=0, join=1, bounce=2, settle=3)[b.phase], b.hits, *(s["place"] or (np.nan,) * 3), *(b.next or (np.nan,) * 3), *b.lean, b.e, b.ref[0][0], b.ref[1][0], b.past[-1][1], *(got[4:7] if got and len(got) > 6 else (np.nan,) * 3)))
        if b.phase in ("join", "bounce") and b.done and came is None and s["place"]:
            came = s["place"][:2]                               # about where it first met the paddle
        if todo is not None:
            if t > at:
                if not todo:
                    return None
                v = todo.pop(0); swing(b, t, v); out.append(dict(speed=v, ends=b.ends)); at = t + EVERY
        elif b.over:
            if over is None:
                over = t; out.append(dict(t=round(t, 2), hits=b.hits, strokes=b.active, why=b.why, tops=[round(float(x), 1) for x in b.tops], e=round(b.e, 2), lean=[round(float(x), 1) for x in b.lean])); late = timing.learn() if timing else None; out[-1] |= dict(late=round(1000 * late)) if late is not None else {}; say(f"  ball {len(out)}: {b.hits} hits, {b.active} strokes; {b.why}" + (f"; it landed {1000 * late:+.0f} ms from the beat" if late is not None else ""))
                tip = hint(*came) if came and b.hits < 10 else None; out[-1] |= dict(came=[round(float(v), 1) for v in came]) if came else {}; came = None
                if tip and not air and hasattr(world, "speak"):
                    world.speak(tip)
            elif t > over + 1.5:
                b.again(); over = came = None
                if air:
                    air.drop(timing.next(t + 2.4) if timing else t + (2.5 if b.beat else 1.0))
                elif b.start == "still" or b.servo != "rhythm":
                    world.beep()
                else:
                    bell = True
        if bell and b.ready:                                   # in full swing: only now is it worth letting go
            bell = False; world.beep("Glass")
        return goal
    try:
        L.run(decide, seconds)
    finally:
        if todo is None and b.phase in ("join", "bounce"):
            out.append(dict(t=round(world.now() - t0, 2), hits=b.hits, strokes=b.active, why="time was up"))
        play.notes = B.square(notes)
    return out


def swings(log, out, reach=22.0):
    """What the wrist made of each stroke -> rows: asked cm/s, done at the end, fastest, ms early (-) or late, deg off level at the end"""
    t, q = log[:, 0], log[:, 1]; rows = []
    for s in out:
        m = (t > s["ends"] - .15) & (t < s["ends"] + .12)
        if m.sum() < 10:
            continue
        T, v = t[m], -np.gradient(np.convolve(np.pad(q[m], 2, "edge"), np.ones(5) / 5, "valid"), t[m]) * reach * D; before = q[(t > s["ends"] - .6) & (t < s["ends"] - .3)]
        rows.append((s["speed"], np.interp(s["ends"], T, v), v.max(), 1000 * (T[v.argmax()] - s["ends"]), np.interp(s["ends"], t, q) - before.mean()))
    return np.array(rows).reshape(-1, 5)


def stiffen(bus, to, say=print):
    """The stiffness (P gain) of the wrist's flex motor: 32 as always, up to 64. The motor forgets it when it loses power (its lock is on)"""
    to = int(min(max(to, 16), 64))
    for _ in range(5):
        try:
            bus.sync_write("P_Coefficient", {"wrist_flex": to}, normalize=False, num_retry=3); got = int(bus.sync_read("P_Coefficient", ["wrist_flex"], normalize=False, num_retry=3)["wrist_flex"])
            if got == to:
                say(f"wrist flex motor: stiffness {to}"); return True
        except Exception as e:  # noqa: BLE001
            say(f"wrist flex motor: {e}")
        time.sleep(.02)
    say(f"THE WRIST FLEX MOTOR DID NOT TAKE THE STIFFNESS {to}"); return False


def nudges(L, lean, sizes=(3.0, 5.0)):
    """slowly to level, still for .8 s, then quick tilts of flex from level and back -> log rows. Raises Stop if the wrist trembles while it should be still"""
    level = np.array([-lean[0], -lean[1]]); plan = [(2.2 + .8 * i + (.35 if back else 0), 0.0 if back else s) for i, s in enumerate([v * k for v in sizes for k in (1, -1)]) for back in (False, True)]; a = len(L.log); start = np.array(L.w.tilt(), float); L.last = start.copy(); seen = []

    def decide(k, now, tilt, pic):
        seen.append(tilt[0]); goal = start + (level - start) * min(now / 1.0, 1.0)
        if 1.8 < now < 2.2 and np.ptp(seen[-40:]) > 1.2:
            raise B.Stop("the wrist trembles")
        for at, to in plan:
            if now >= at:
                goal[0] = level[0] + to
        return goal
    L.run(decide, 2.2 + .8 * len(sizes) * 2 + .4); return np.array(L.log[a:])


def follows(rows):
    """the wrist model's lag (s) and friction (deg) that fit the quick tilts best -> (rms deg, lag, friction, zero), trembling while still (deg)"""
    t, q, g = rows[:, 0], rows[:, 1], rows[:, 3]; still = (t > 1.8) & (t < 2.2); best = (9.0,); use = t > 2.0
    for lag in (.008, .010, .0115, .013, .0155, .018, .0215, .026, .031, .037):
        for rub in (.25, .4, .55, .7, .9):
            for home in np.arange(-1.6, 1.3, .4):
                j = WM.Joint(**(WM.FLEX | dict(lag=lag, rub=rub, home=home)), at=q[0], goal=g[0], dt=.002); out = np.empty(len(t)); out[0] = q[0]
                for i in range(1, len(t)):
                    for _ in range(max(1, round((t[i] - t[i - 1]) / .002))):
                        j.step(g[i - 1])
                    out[i] = j.angle
                e = float(np.sqrt(np.mean((out - q)[use] ** 2))); best = min(best, (e, lag, rub, round(float(home), 1)))
    return best, float(np.std(q[still]))


def flicks(L, lean, t0=.6):
    """Quick tilts from level and back: far edge down, up, left edge down, up. -> log rows, [(time, joint, from, to)]"""
    level = np.array([-lean[0] - FLEX[3], -lean[1] - ROLL[3]]); plan = []; t = t0
    for _ in range(2):
        for joint in (0, 1):
            for size in (5.0, -5.0):
                plan += [(t, joint, 0.0, size), (t + .35, joint, size, 0.0)]; t += .9

    def decide(k, now, tilt, pic):
        goal = level.copy()
        for at, joint, _, to in plan:
            if now >= at:
                goal[joint] = level[joint] + to
        return goal
    a = len(L.log); L.last = level.copy(); L.run(decide, t); return np.array(L.log[a:]), plan


def rises(log, plan):
    """ms until a joint has done half and 85 % of each quick tilt -> {joint: (half, most)}"""
    out = {}
    for joint in (0, 1):
        r = []
        for at, j, old, new in plan:
            m = (log[:, 0] >= at) & (log[:, 0] < at + .33); t, q = log[m, 0] - at, log[m, 1 + joint]
            if j == joint and m.sum() > 10:
                done = (q - q[0]) / (new - old); r.append([1000 * t[np.argmax(done > f)] if (done > f).any() else np.nan for f in (.5, .85)])
        out[joint] = np.nanmedian(np.array(r), 0)
    return out


SHUT = ((None, 0), (8, 20), (6, 40), (5, 60), (4, 80), (3, 100))         # ms, gain; None: automatic


def shutter(eye, folder=None, rounds=3, now=time.perf_counter, wait=time.sleep):
    """a ball held still, seen with every setting in turn -> rows: round, setting, found, u, v, r, brightness and colourfulness of its middle"""
    R = []
    for k in range(rounds):
        for i, (ms, gain) in enumerate(SHUT):
            if not (exposure.auto() if ms is None else exposure.fixed(ms, gain)):
                raise B.Stop("the camera does not take the setting")
            eye.colour = "sharp" if ms else "orange"
            wait(.45 if ms else .9); t = now(); n = eye.out[0]            # automatic needs longer to settle
            while now() - t < .5:
                if eye.out[0] == n:
                    wait(.004); continue
                n, _, o = eye.out; img = eye.img; row = (k, i, 0.0, *(np.nan,) * 5)
                if o:
                    u, v, r = o[:3]; c = img[max(int(v - .4 * r), 0):int(v + .4 * r) + 1, max(int(u - .4 * r), 0):int(u + .4 * r) + 1].reshape(-1, 3).astype(float); row = (k, i, 1.0, u, v, r, c.max(1).mean(), (1 - c.min(1) / np.maximum(c.max(1), 1)).mean()) if len(c) else row
                R.append(row)
            if folder and k == 1:
                import cv2
                cv2.imwrite(str(folder / f"shutter_{ms or 'auto'}.png"), eye.img)
    return np.array(R, float)


def ready(world, long=40.0, now=time.perf_counter, wait=time.sleep):
    """waits until the held ball is seen in 12 pictures in a row, not cut off by the picture's edge, and says what to do"""
    t = told = now(); n = good = 0
    while now() - t < long:
        k, _, o = world.eye.out
        if k != n:
            n = k; good = good + 1 if o and o[1] > 1.1 * o[2] else 0
            if good >= 12:
                world.speak("Good. Keep it still."); wait(1.5); return
        if now() - told > 5:
            told = now(); world.speak("Lower, please." if not o or o[1] <= 1.1 * o[2] else "Still, please.")
        wait(.005)
    raise B.Stop("the ball was not seen")


def shortest(R, say=print):
    """-> the shortest setting with which the ball is found as well as on automatic and its size is as steady, or None"""
    f = lambda i, k=None: R[(R[:, 1] == i) & ((R[:, 0] == k) if k is not None else True)]; sizes = lambda i: [np.nanmedian(q[:, 5]) if (q := f(i, k))[:, 2].any() else np.nan for k in np.unique(R[:, 0])]
    shaky = lambda i: np.nanmedian([np.nanstd(q[:, 5]) if (q := f(i, k))[:, 2].any() else np.nan for k in np.unique(R[:, 0])]); base, calm, ok = sizes(0), shaky(0), []
    for i, (ms, gain) in enumerate(SHUT):
        z = f(i); share = z[:, 2].mean() if len(z) else 0.0; big = float(np.nanmedian(np.array(sizes(i)) / base)) if share else np.nan; say(f"{'automatic' if ms is None else f'{ms} ms, gain {gain}':16s} found in {share:4.0%} of {len(z)} pictures; looks {big:.3f} times as large, size steady to {shaky(i) if share else np.nan:.2f} px; brightness {np.nanmean(z[:, 6]) if share else 0:.0f}, colour {np.nanmean(z[:, 7]) if share else 0:.2f}")
        if ms and share >= .95 and np.nanmean(z[:, 7]) > .15 and .8 < big < 1.25 and shaky(i) < 1.5 * calm + .4:
            ok.append(dict(ms=ms, gain=gain, larger=big))
    return min(ok, key=lambda q: q["ms"]) if ok and f(0)[:, 2].mean() > .8 else None


def quick(bus, on, say=print):
    """The motors never speed up quicker than their setting `Acceleration` (254 = 2232 deg/s2), 0 = no limit. On the arm
    lifting it made no difference (`flick`, 27 Dec 2026): what costs the time is that nothing happens for 30 to 55 ms after a new goal. on: 0 for the two wrist motors; off: back to 254. It is kept in the motor's working memory only. -> did both take it?"""
    want = 0 if on else 254; both = ("wrist_flex", "wrist_roll")
    for _ in range(5):
        try:
            bus.sync_write("Acceleration", {j: want for j in both}, normalize=False, num_retry=3); got = bus.sync_read("Acceleration", list(both), normalize=False, num_retry=3)
            if all(int(got[j]) == want for j in both):
                say(f"wrist motors: acceleration setting {want}" + (" (no limit)" if on else "")); return True
        except Exception as e:  # noqa: BLE001
            say(f"wrist motors: {e}")
        time.sleep(.02)
    say(f"THE WRIST MOTORS DID NOT TAKE THE ACCELERATION SETTING {want}"); return False


def report(folder, say=print):
    folder = Path(folder); d = json.loads((folder / "juggle.json").read_text()); log = np.load(folder / "log.npz")["log"]
    if d["step"] == "swing":
        R = swings(log, d["out"])
        for v in sorted(set(R[:, 0])):
            r = R[R[:, 0] == v]; say(f"asked {v:.0f} cm/s: at the end {r[:, 1].mean():.0f} ({', '.join(f'{x:.0f}' for x in r[:, 1])}), fastest {r[:, 2].mean():.0f}, {r[:, 3].mean():+.0f} ms from the end, {r[:, 4].mean():+.1f} deg off level there")
        return R
    for i, o in enumerate(d["out"]):
        say(f"ball {i + 1} at {o['t']} s: {o['hits']} hits, {o['strokes']} strokes; {o['why']}; tops {o.get('tops')} cm; bounciness {o.get('e')}, lean {o.get('lean')}")
    if (folder / "sound.wav").exists() and not (folder / "ticks.wav").exists():      # the ticks would count as hits
        import wave

        import drops
        w = wave.open(str(folder / "sound.wav")); x = np.frombuffer(w.readframes(w.getnframes()), np.int16); k = drops.knocks(x, w.getframerate())[:, 0]; best = []; run = []
        for a in k:                                                  # hits follow each other by .1 to .4 s
            run = run + [a] if run and .1 < a - run[-1] < .4 else [a]; best.append(list(run))
        long = max(best, key=len, default=[]); say(f"by the sound: the longest row is {len(long)} hits, {np.round(1000 * np.diff(long)).astype(int).tolist()} ms apart")
    return d["out"]


def main(a):
    import feel as F
    step = a[0]; opt = lambda k, v: float(a[a.index(k) + 1]) if k in a else v; seconds = min(opt("--seconds", 60.0), 180.0)
    if step == "swing":
        seconds = 2.5 + EVERY * (len(SPEEDS) + 1)
    way = a[a.index("--way") + 1] if "--way" in a else None; ticks = timing = None
    if way and (way not in ("beat", "swing", "still") or step not in ("air", "go")):
        sys.exit(__doc__)
    open_ = None if step in ("expose", "air") else (None if a[a.index("--shutter") + 1] == "auto" else dict(ms=float(a[a.index("--shutter") + 1]), gain=int(a[a.index("--shutter") + 2]))) if "--shutter" in a else exposure.chosen() if way else None; shut = False
    k = 32.0
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, signal.default_int_handler)
    folder = B.HERE / "runs" / f"{time.strftime('%m%d_%H%M%S')}_{step}"; folder.mkdir(parents=True); world = L = mic = b = None; fast = firm = False; out = []; play.notes = np.zeros(0)
    try:
        world = B.Real("orange", folder); world.give = 10.0; world.eye.red = True; pad, lean = F.glance(world); world.eye.red = False; world.eye.air = see.above(pad); world.eye.streak = True; world.eye.box = (60, 0, 600, 230)
        if open_:                                                 # after the look at the paddle, which needs the usual picture
            shut = True
            if not exposure.fixed(open_["ms"], open_["gain"]):
                raise B.Stop("the camera does not take the shutter time")
            world.eye.colour = "sharp"
        L = B.Loop(world, F.STEEP)
        if ("--stiff" in a or way) and step != "stiff":           # the new ways are made for 64
            firm = True; k = float(np.clip(opt("--stiff", 64 if way else 32), 32, 64)); WM.FLEX |= dict(lag=WM.FLEX["lag"] * 32 / k, rub=WM.FLEX["rub"] * 32 / k)
            if not stiffen(world.arm.bus, k):
                raise B.Stop("the wrist motor keeps its stiffness")
        if way:
            b = Bouncer(pad, lean, cam_delay=B.facts()["cam_delay"], **ways(way) | (exposure.differs(open_, WAYS["margin"], SIGHT) if open_ else {}) | dict(e0=float(np.clip(opt("--e", WAYS["e0"]), .55, .92)))); import rhythm; rhythm.library()
        b = b or Bouncer(pad, lean, height=float(np.clip(opt("--height", 6.5 if "--old" in a or step == "swing" else HEIGHT), 3, 9)), cam_delay=B.facts()["cam_delay"], **(REAL if "--old" in a or step == "swing" else PLANNED) | dict(e0=float(np.clip(opt("--e", .68 if "--old" in a else .66), .55, .92))) | STEPS.get(step, {})); air = Air(pad, lean, e=b.e0, **(dict(dull=b.dull, high=dict(beat=9.5, swing=12.0, still=20.0)[way], first=6.0) if way else {})) if step == "air" else None
        if "--quick-wrist" in a:
            fast = True
            if not quick(world.arm.bus, True):
                raise B.Stop("the wrist motors keep their limit")
        if step == "swing":
            world.speak("Swinging without a ball. Hands away.")
        elif step == "stiff":
            world.speak("Small quick tilts without a ball. Hands away."); firm = True; done = {}
            for p in (32, 48, 64):
                if not stiffen(world.arm.bus, p):
                    raise B.Stop("the wrist motor keeps its stiffness")
                done[p] = nudges(L, lean); np.savez(folder / f"stiff_{p}.npz", log=done[p])
            stiffen(world.arm.bus, 32)
            for p, r in done.items():
                (err, lag, rub, home), shake = follows(r); print(f"stiffness {p}: lag {1000 * lag:.0f} ms, friction {rub:.2f} deg, zero {home:+.1f} (the model fits to {err:.2f} deg); trembles {shake:.2f} deg when still")
        elif step == "flick":
            world.speak("Quick tilts without a ball. Hands away."); R = []
            for fast in (False, True):
                if fast and not quick(world.arm.bus, True):
                    raise B.Stop("the wrist motors keep their limit")
                rows, plan = flicks(L, lean); R.append(rises(rows, plan)); np.savez(folder / f"flick_{'no_limit' if fast else 'limit'}.npz", log=rows, plan=np.array(plan))
            for joint, name in enumerate(("forward/back", "left/right")):
                print(f"{name}: half way after {R[0][joint][0]:.0f} ms with the limit, {R[1][joint][0]:.0f} without; 85 % after {R[0][joint][1]:.0f} and {R[1][joint][1]:.0f} ms")
        elif step == "expose":
            shut = True; world.speak("Hold the ball three fingers above the middle of the paddle, with two fingers from above."); time.sleep(5); ready(world); R = shutter(world.eye, folder); np.save(folder / "shutter.npy", R); best = shortest(R)
            if best:
                exposure.FILE.write_text(json.dumps(best) + "\n")
            print("chosen:", best or "none, automatic stays")
        elif step == "air":
            world.speak("The paddle plays with a ball that is not there. Hands away.")
        else:
            import drops
            mic = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "avfoundation", "-i", f":{drops.MIC}", "-t", str(seconds + 9), "-ac", "1", str(folder / "sound.wav")], stdin=subprocess.DEVNULL, stderr=(folder / "sound.txt").open("w")); world.speak("Ready. Drop the ball on the middle." if not way else "Hands away. The paddle waits still. Drop from a spread hand high." if way == "still" else "Hands away. The paddle starts to swing. Wait for the bell" + (", then let go on a high tick." if way == "beat" else ", then drop the ball."))
        if way:
            time.sleep(5.8 if step == "go" and way != "still" else 4.2)      # until it is said: the ticks must not begin over the voice
        if way == "beat":
            import beat
            ticks = beat.Ticks(folder, 4 / b.how["f"], seconds + 6)
        if step not in ("flick", "stiff", "expose"):
            if ticks:
                timing = Timing(b, ticks.start(), ticks.every)
            play(world, b, step, seconds, L, out=out, air=air, timing=timing)              # filled as it goes: a round stopped by hand keeps its balls
        if step == "swing":
            time.sleep(.5); after = F.deep(world.tilt()); print("lean before", np.round(lean, 1), "after", None if after is None else np.round(after, 1))
        world.speak("Thank you.")
    except (B.Stop, KeyboardInterrupt, ValueError, RuntimeError, OSError) as e:
        print(f"\nstopped: {str(e) or 'by hand'}. The arm holds where it is.")
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM):              # a second Ctrl-C must not leave the motor stiff and the paddle tilted
            signal.signal(sig, signal.SIG_IGN)

        def save():
            how = dict(shutter=open_, way=way, stiff=k if firm and step != "stiff" else 32, plan=b.how if b else {}, e0=b.e00 if b else None, shift=b.shift if b else None, ticks=(timing.began - L.t0, timing.every) if timing and timing.zero is not None else None, paddle=dict(f=float(pad.f), o=list(map(float, pad.o)), fwd=list(map(float, pad.fwd)), left=list(map(float, pad.left))))
            np.savez(folder / "log.npz", log=B.square(L.log), notes=play.notes, joints=np.array(getattr(world, "joints", [])), pictures=np.array(getattr(getattr(world, "eye", None), "times", [])) - getattr(L, "t0", 0.0), scene=np.array(getattr(getattr(world, "scene", None), "times", [])) - getattr(L, "t0", 0.0), began=getattr(L, "t0", 0.0)); (folder / "juggle.json").write_text(json.dumps(dict(step=step, quick_wrist=fast, out=out, lean=list(map(float, lean)), how=how), default=float))

        def listen():
            try:
                mic.wait(6)
            except subprocess.TimeoutExpired:
                mic.terminate(); mic.wait(3)
        for needed, what in ((ticks, lambda: ticks.stop()), (shut, exposure.auto), (fast, lambda: quick(world.arm.bus, False)), (firm, lambda: stiffen(world.arm.bus, 32)), (world, lambda: world.close()), (L, save), (mic, listen)):
            if needed:
                try:
                    what()
                except Exception as e:  # noqa: BLE001  the next ones still have to be done
                    print("while closing:", repr(e))
        if world:
            print("films, sound and log in", folder, "\nThe arm is still holding and warming up. When you stop: $PY rig.py rest --i-may-move-the-arm")
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, signal.default_int_handler)
    if L and len(L.log) > 100 and step not in ("flick", "stiff", "expose"):
        report(folder)
        if way and step == "air":
            import hand
            try:
                c = hand.check(folder, True)
            except Exception as e:  # noqa: BLE001  the round itself went well
                c = print("the film could not be judged:", repr(e))
            # does the hand move as believed? If the film says otherwise, that is used from now on
            if c:
                if hand.current():
                    print(f"Another hand than that of 28 Dec 2026. Before a ball: $PY try_rhythm.py fit {way}      # 5 minutes, without the arm")
                print("With this hand, on the pretend arm:", flush=True); subprocess.run([sys.executable, str(B.HERE / "try_rhythm.py"), way, "150", "case=film"])


class Toy:
    """A pretend arm with a ball that bounces, for trying this program. The class itself is tried harder in try_bounce.py"""

    def __init__(self, pad, lean, seed=0, e=.68, true=False, hand=None, high=(9.0, 9.0)):
        self.hand, self.high, self.timing = None if hand is None else WM.OneSided(-lean[0], **hand), high, None
        self.g = np.random.default_rng(seed); self.pad, self.lean, self.e = pad, np.array(lean, float), e; self.t = 0.0; self.q = -self.lean.copy(); self.v = np.zeros(2); self.goals = [(0.0, self.q.copy())]; self.true = WM.Wrist(*self.q, home=(self.g.uniform(-1.5, .9), self.g.uniform(-.6, .7))) if true else None; self.out = (0, 0.0, None); self.shots = []; self.next = 0.0; self.n = 0
        n = np.cross(pad.fwd, pad.left); self.up = -n if n[1] > 0 else n; self.X = None; self.free = 1.5; self.hits = []; self.said = []; self.f0 = self.q[0]; self.enc = self.q.copy(); self.new()

    def new(self):
        self.X = np.array([*self.g.uniform(-1, 1, 2), self.g.uniform(*self.high)]); self.V = np.zeros(3); self.hits.append(0)

    def now(self):
        return self.t

    def wait(self, t):
        while self.t < t - 1e-9:
            self.step(.001)

    def step(self, dt):
        self.t += dt; goal = next(g for s, g in reversed(self.goals) if s <= self.t - (0 if self.true else .045) or s == 0.0)
        if self.true:                                                # the wrist model (wrist_model.py)
            self.q = np.array(self.true.step(goal)[0]); self.v = np.array(self.true.speed); self.enc = self.q.copy()
            if self.hand:                                            # what no encoder sees
                self.q[0] = self.hand.step(self.q[0], self.v[0], dt); self.v[0] = self.hand.speed
        for i, (w, z, rub, sag) in enumerate(() if self.true else (REAL["flex"], REAL["roll"])):
            pull = goal[i] - self.q[i] + sag; v = self.v[i]
            if v == 0 and abs(pull) < 1.3 * rub:
                continue
            nv = v + dt * (w * w * (pull - rub * np.sign(v or pull)) - 2 * z * w * v); self.v[i] = 0.0 if nv * v < 0 and abs(pull) < 1.3 * rub else nv; self.q[i] += self.v[i] * dt
        P, R = (self.q + self.lean) * D; w = -(22 + (self.X[0] if self.X is not None else 0)) * self.v[0] * D
        if self.X is not None and self.t > self.free:
            self.X = self.X + self.V * dt; self.V[2] -= G * dt; h = -22 * (self.q[0] - self.f0) * D - self.X[0] * P - self.X[1] * R
            if self.X[2] < h:
                off = np.hypot(*self.X[:2]) > 7; vr = w - self.V[2]; self.hits[-1] += not off; self.V[:2] = .6 * self.V[:2] + (1 + self.e - .5) * vr * np.array([P, R]); self.V[2] = w + self.e * vr; self.X[2] = h + 1e-3
                if off or self.V[2] < 15:                            # gone, or it lies there and is picked up; the next one comes 3 s later
                    self.X = None; self.free = self.t + 4.0; self.new()
                    if self.timing:
                        self.free = self.timing.next(self.free - self.timing.zero) + self.timing.zero
        if self.t >= self.next:
            self.next += 1 / 30; x = self.X; z0 = x[2] + 22 * (self.q[0] - self.f0) * D; C = self.pad.o + self.pad.fwd * (x[0] - z0 * P) + self.pad.left * (x[1] - z0 * R) + self.up * (z0 + x[0] * P + x[1] * R)
            uv = 320 + self.pad.f * C[0] / C[2], 180 + self.pad.f * C[1] / C[2], self.pad.f * 2 / C[2] * self.g.normal(1, .015); self.shots.append((self.t + .046, uv if uv[1] > 5 and self.g.random() > .05 else None))
        while self.shots and self.shots[0][0] <= self.t:
            t, uv = self.shots.pop(0); self.n += 1; self.out = (self.n, t, uv)

    def tilt(self):
        return np.round((self.enc if self.hand else self.q) / .0879) * .0879

    def send(self, goal):
        self.goals = self.goals[-12:] + [(self.t, np.round(np.asarray(goal) / .0879) * .0879)]

    def picture(self):
        return self.out

    def beep(self, name=""):
        self.said.append("beep")


def test(quiet=True):
    """every step on the pretend arm"""
    d = json.loads((B.HERE / "shape.json").read_text()); pad = see.Shape(*(d[k] for k in "fabe")).paddle(d["pose"]); lean = (9.3, 5.4); good = True; say = (lambda *a: None) if quiet else print
    w = Toy(pad, lean); L = B.Loop(w, 24.0); b = Bouncer(pad, (9.0, 5.0), e0=.68, **REAL); out = play(w, b, "swing", 2.5 + EVERY * 13, L, say); R = swings(np.array(L.log), out); err = np.abs(R[:, 1] - R[:, 0]).max(); ok = len(R) == 12 and err < 7 and np.abs(R[:, 4]).max() < 1.2; good &= ok
    print("ok  " if ok else "FAIL", f"swing: {len(R)} strokes, worst {err:.1f} cm/s from what was asked, {np.abs(R[:, 4]).max():.1f} deg off level")
    for step, least, most in (("tilt", 2, 9), ("one", 3, 11), ("three", 5, 13), ("go", 12, 999)):
        H, S = [], []
        for seed in range(3):
            w = Toy(pad, lean, seed); L = B.Loop(w, 24.0); b = Bouncer(pad, (9.6, 5.0), e0=.68, height=6.5, **REAL, **STEPS[step]); out = play(w, b, step, 16.0, L, say); H += w.hits[:-1] if len(w.hits) > 1 and step != "go" else w.hits[:1]; S += [o["strokes"] for o in out]; q = np.array(L.log); jump = np.abs(np.diff(q[:, 3:5], axis=0)).max(); far = np.abs(q[:, 3:5] + w.lean).max()
        want = dict(tilt=0, one=1, three=3).get(step, 99); ok = least <= np.median(H) <= most and max(S, default=0) <= want and jump <= 2.01 and far < 9.5; good &= ok
        print("ok  " if ok else "FAIL", f"{step}: hits {H}, strokes {S}; goals within {far:.1f} deg of level, {jump:.1f} deg a tick at most")
    asis = dict(WM.FLEX)
    for way, step, high, least in (("beat", "go", (8.5, 10.5), 20), ("swing", "go", (10, 14), 5), ("still", "go", (17, 23), 10), ("beat", "air", (9, 9), 20)):      # in step with the hand's own swing, on an arm whose hand hangs on the play seen in the film
        H, late, far, jump, slow, why = [], [], 0, 0, [], []; WM.FLEX |= dict(lag=asis["lag"] / 2, rub=asis["rub"] / 2)
        for seed in range(3):
            w = Toy(pad, lean, seed, .67, True, hand={}, high=high); L = B.Loop(w, 24.0); b = Bouncer(pad, (9.6, 5.0), **ways(way)); timing = w.timing = Timing(b, .7, 4 / b.how["f"], seed) if way == "beat" else None; w.free = 1e9 if step == "air" else 5.0; tick = b.tick
            if timing:
                timing.zero = 0.0; w.free = 1e9 if step == "air" else timing.next(5.0); timing.zero = None

            def timed(*x, tick=tick):
                c = time.perf_counter(); r = tick(*x); slow.append(1000 * (time.perf_counter() - c)); return r
            pics, few = w.picture, [0]

            def picture(pics=pics, few=few):                         # as the real eye gives them: the streak is measured in some pictures only
                p = pics(); few[0] += 1; return (*p[:2], (*p[2][:3], 0.0, 0.0, 0.0)) if p and p[2] and few[0] % 3 else p
            w.picture = picture; b.tick = timed; out = play(w, b, step, 26.0, L, say, air=Air(pad, lean, .67, .0005, seed, high=9.5, first=6.0) if step == "air" else None, timing=timing); H += [o["hits"] for o in out]; late += timing.late if timing else []; why += [o["why"] for o in out]; q = np.array(L.log); jump = max(jump, np.abs(np.diff(q[:, 3:5], axis=0)).max()); far = max(far, np.abs(q[:, 3:5] + w.lean).max())
        ok = len(H) and np.median(H) >= least and jump <= 2.01 and far < 9.5; good &= bool(ok)
        print("ok  " if ok else "FAIL", f"{step} --way {way}: hits {H}; goals within {far:.1f} deg of level, {jump:.1f} deg a tick at most; thinking {np.mean(slow):.1f} ms, 99 % under {np.quantile(slow, .99):.1f}, worst {max(slow):.1f}" + (f"; landed {late} ms off the beat" if late else "") + ("" if quiet else f" {why}"))
    WM.FLEX |= asis
    for step, k, least in (("one", 1, 3), ("go", 1, 6), ("air", 1, 6), ("go", 2, 10), ("air", 2, 10)):      # looking ahead, on a wrist that follows the wrist model; k: how much stiffer
        H, S, far, jump, slow, e = [], [], 0, 0, [], .66; WM.FLEX |= dict(lag=asis["lag"] / k, rub=asis["rub"] / k)
        for seed in range(2):
            w = Toy(pad, lean, seed, e, True); w.free = 1e9 if step == "air" else w.free; L = B.Loop(w, 24.0); b = Bouncer(pad, (9.6, 5.0), height=HEIGHT, **PLANNED | dict(e0=e) | STEPS[step]); tick = b.tick

            def timed(*x, tick=tick):
                c = time.perf_counter(); r = tick(*x); slow.append(1000 * (time.perf_counter() - c)); return r
            b.tick = timed; out = play(w, b, step, 9.0, L, say, air=Air(pad, lean, e, seed=seed) if step == "air" else None); H += [o["hits"] for o in out]; S += [o["strokes"] for o in out]; q = np.array(L.log); jump = max(jump, np.abs(np.diff(q[:, 3:5], axis=0)).max()); far = max(far, np.abs(q[:, 3:5] + w.lean).max())
        ok = len(H) and max(H) >= least and jump <= 2.01 and far < 9.5 and (step != "one" or max(S) <= 1); good &= bool(ok)
        print("ok  " if ok else "FAIL", f"looking ahead, {step}, wrist x{k}: hits {H}, strokes {S}; goals within {far:.1f} deg of level, {jump:.1f} deg a tick at most; thinking {np.mean(slow):.1f} ms, 99 % under {np.quantile(slow, .99):.1f}, worst {max(slow):.1f}")
    for k in (1, 2):
        WM.FLEX |= dict(lag=asis["lag"] / k, rub=asis["rub"] / k); w = Toy(pad, lean, 3, .66, True); w.free = 1e9; w.true = WM.Wrist(1.0, 0.0); w.q = np.array([1.0, 0.0]); r = nudges(B.Loop(w, 24.0), lean); WM.FLEX |= asis; (err, lag, rub, home), shake = follows(r); ok = abs(lag * k / asis["lag"] - 1) < .25 and err < .25; good &= ok
        print("ok  " if ok else "FAIL", f"stiff: a wrist with {1000 * asis['lag'] / k:.0f} ms lag and {asis['rub'] / k:.2f} deg friction is found to have {1000 * lag:.0f} ms and {rub:.2f} deg ({err:.2f} deg off)")
    w = Toy(pad, lean, 3, .66, True); w.free = 1e9; calm = w.tilt; w.tilt = lambda: calm() + np.array([1.0 * np.sin(60 * w.t), 0.0])
    try:
        nudges(B.Loop(w, 24.0), lean); ok = False
    except B.Stop:
        ok = w.t < 2.3
    good &= ok; print("ok  " if ok else "FAIL", f"stiff: a wrist that trembles by 1 deg is noticed after {w.t:.1f} s, before the first quick tilt")
    WM.FLEX |= asis; w = Toy(pad, lean); L = B.Loop(w, 24.0); rows, plan = flicks(L, lean); r = rises(rows, plan); off = np.abs(rows[:, 3:5] + w.lean).max(); ok = len(plan) == 16 and all(20 < v < 300 for k in r.values() for v in k) and off < 6.5; good &= ok
    print("ok  " if ok else "FAIL", f"flick: 85 % after {r[0][1]:.0f} and {r[1][1]:.0f} ms; goals within {off:.1f} deg of level")
    class Bus:
        """motors that lose the first `deaf` orders"""
        def __init__(self, deaf):
            self.a, self.deaf = dict(shoulder_pan=254, elbow_flex=254, wrist_flex=254, wrist_roll=254), deaf

        def sync_write(self, what, to, **k):
            self.deaf -= 1
            if what == "Acceleration" and self.deaf < 0:
                self.a.update(to)

        def sync_read(self, what, js, **k):
            return {j: self.a[j] for j in js}
    bus = Bus(2); up = quick(bus, True, say) and (bus.a["wrist_flex"], bus.a["wrist_roll"], bus.a["shoulder_pan"]) == (0, 0, 254); back = quick(bus, False, say) and set(bus.a.values()) == {254}; ok = up and back and not quick(Bus(99), True, say); good &= ok
    g = np.random.default_rng(0); R = np.array([(k, i, float(q), *((300 + g.normal(), 100, 30 * (1.04 if i else 1) + g.normal(0, .3 if i < 5 else 3), 200, .6) if q else (np.nan,) * 5)) for k in range(3) for i in range(6) for q in g.random(15) < (1.0 if i < 4 else .99 if i == 5 else .6)]); r = shortest(R, say); d = exposure.differs(r, .009, SIGHT) if r else {}; dark = R.copy(); dark[:, 2:] = np.nan; dark[:, 2] = 0; lamp = R.copy(); lamp[:, 7] = 0
    ok2 = r and (r["ms"], r["gain"]) == (5, 60) and abs(r["larger"] - 1.04) < .01 and abs(d["margin"] - .00425) < 1e-6 and d["sight"]["rs"] == exposure.SHARP["rs"] and d["sight"]["row"] == SIGHT["row"] and shortest(dark, say) is None and shortest(lamp, say) is None; good &= bool(ok2); print("ok  " if ok2 else "FAIL", f"shutter: of settings that lose the ball or shake its size none is chosen, a lamp neither, but {r}")
    print("ok  " if ok else "FAIL", "quick wrist: set, put back, and a motor that does not listen is noticed")
    return bool(good)


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[:1] == ["test"]:
        sys.exit(not test("-v" not in a))
    if a and Path(a[0]).is_dir():
        report(a[0]); sys.exit()
    if not a or a[0] not in ("swing", "flick", "stiff", "expose", *STEPS) or "--i-may-move-the-arm" not in a:
        sys.exit(__doc__)
    main(a)
