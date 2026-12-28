"""Keeps a ping-pong ball on the paddle in the arm's jaws. First: rig.py present, grip.

    source ~/so101/config.sh          # every command also takes --pretend (no arm, no camera) and --ball orange|white|yellow
    $PY balance.py measure   --i-may-move-the-arm     # no ball: small wiggles -> delay of the camera, friction of the wrist (20 s)
    $PY balance.py calibrate --i-may-move-the-arm     # you roll the ball over the paddle and round its rim, 20 s; the arm only holds
    $PY balance.py tilt      --i-may-move-the-arm     # ball in the middle, three times -> how level is it? does the ball roll the way it should?
    $PY balance.py go        --i-may-move-the-arm [--seconds 60] [--circle 3]     # the real thing

Every run leaves runs/<time>_<command>/ with the log, both cameras' films and the result. Ctrl-C at any time: level, holding.
"""
from __future__ import annotations

import json
import queue
import subprocess
import sys
import threading
import time
from dataclasses import replace
from pathlib import Path

import cv2
import numpy as np

sys.dont_write_bytecode = True
import see  # noqa: E402
import sim  # noqa: E402
from control import ROLL, TICK, Balancer  # noqa: E402

HERE = Path(__file__).resolve().parent
FILE = HERE / "arm.json"                # what was measured: cam_delay, lean, friction
MOST = 15.0                             # deg: no goal further than this from level, whatever the controller asks
JUMP = 2.0                              # deg: no goal may change by more in one tick


class Stop(Exception):
    pass


def facts(**new):
    d = json.loads(FILE.read_text()) if FILE.exists() else {}
    if new:
        d.update(new, updated=time.strftime("%Y-%m-%d %H:%M:%S")); FILE.write_text(json.dumps(d, indent=1) + "\n")
    return d


class Voice(threading.Thread):
    """Says and plays one thing after the other, never two at once. Something new pushes out what has not begun yet."""

    def __init__(self):
        super().__init__(daemon=True); self.todo = queue.Queue(); self.start()

    def run(self):
        while (c := self.todo.get()) is not None:
            subprocess.run(c)

    def put(self, *cmd, now=False):
        while now and not self.todo.empty():
            self.todo.get_nowait()
        self.todo.put(cmd)


class Real:
    """The arm and the wrist camera. Tilt 0: far edge down, tilt 1: the arm's left edge down, both deg from level."""

    def __init__(self, colour, folder, look=True):
        import kin
        import rig
        self.kin, self.rig, self.folder, self.voice = kin, rig, folder, Voice()
        self.eye = see.Eye(see.WRIST, colour, folder / "wrist.mp4", look); self.scene = see.Eye(see.SCENE, film=folder / "scene.mp4", look=False)
        self.eye.start(); self.scene.start(); self.arm = None; self.joints = []      # every reading: s, the five joints in deg
        try:
            t = time.perf_counter()
            while self.eye.out is None:                      # before the arm moves
                if time.perf_counter() - t > 5:
                    raise Stop("the wrist camera gives no picture")
                time.sleep(.05)
            self.arm = rig.Arm(); self.arm.start(); self.arm.level()
            self.home = dict(self.arm.goal); d = kin.to_deg(rig.middle([self.arm.raw() for _ in range(3)])); self.at0 = d
            self.last = np.array([kin.fk(d[:5])[0][2], d[4] - rig.ROLL_LEVEL]); self.bad = self.odd = self.pushed = 0; self.give = 5.0; self.checked = 0.0
            print("stiffness (P gain):", {j: int(v) for j, v in self.arm.bus.sync_read("P_Coefficient", normalize=False, num_retry=3).items()}, " temperatures:", self.arm.temps())
        except BaseException:
            if self.arm:
                self.arm.close()                             # the motors go on holding
            self.eye.stop(); self.scene.stop(); raise

    now = staticmethod(time.perf_counter)

    def wait(self, t):
        d = t - time.perf_counter()
        if d > 0:
            time.sleep(d)

    def tilt(self):
        try:
            d = self.kin.to_deg({j: int(v) for j, v in self.arm.bus.sync_read("Present_Position", normalize=False).items()}); self.bad = 0
        except Exception:  # noqa: BLE001
            self.bad += 1
            if self.bad > 10:
                raise Stop("the motors do not answer") from None
            return self.last
        self.joints.append((time.perf_counter(), *map(float, d[:5]))); moved = np.abs(d[:3] - self.at0[:3]); self.pushed = self.pushed + 1 if moved.max() > self.give else 0
        if self.pushed > 20:                                 # for 0.2 s, not one wrong reading
            raise Stop(f"the arm was pushed: {dict(zip(self.kin.ARM, moved.round(1)))} deg")
        now = np.array([self.kin.fk(d[:5])[0][2], d[4] - self.rig.ROLL_LEVEL])
        if np.abs(now - self.last).max() > 6 and self.odd < 2:       # 6 deg in one tick: a wrong reading, unless it stays
            self.odd += 1; return self.last
        self.odd = 0; self.last = now; return now

    def send(self, goal):
        k = self.kin.K; g = {"wrist_flex": round(self.home["wrist_flex"] + goal[0] * k), "wrist_roll": round(self.home["wrist_roll"] + goal[1] * k)}
        try:
            self.arm.write(g); self.arm.goal.update(g)
        except Exception:  # noqa: BLE001  one lost packet
            pass
        if self.now() - self.checked > 2:
            self.checked = self.now(); hot = self.arm.hot()
            if hot:
                raise Stop(f"motors too hot: {hot} C. They stay on, or the paddle would fall: HOLD THE PADDLE, then `rig.py release` and `rig.py park` at once")

    def picture(self):
        return self.eye.out

    def close(self):
        try:
            self.arm.move(None, "level", least=1.5, raw={j: self.home[j] for j in ("wrist_flex", "wrist_roll")}); print("temperatures:", self.arm.temps())
        except Exception as e:  # noqa: BLE001
            print("could not level the paddle:", e)
        finally:
            self.arm.close(); self.eye.stop(); self.scene.stop(); self.voice.todo.put(None); self.voice.join(timeout=8)

    def beep(self, name="Tink"):
        self.voice.put("afplay", f"/System/Library/Sounds/{name}.aiff")

    def speak(self, text):
        self.voice.put("say", "-r", "210", text, now=True)


# How the wrist really answers big, quick goals with the paddle in the jaws (fitted to runs/1227_185738_feel: 0.7 and 0.2 deg rms on the half of the run
# not fitted to; joints without weight miss by 2.4 and 0.3). A spring (rad/s) with too little damping (1 = none left over), and a top speed (deg/s).
# In small moves they stick more than in that run: friction and springs below are from the calm run 1227_200321_feel (0.13 and 0.10 deg rms). There the ball stuck to the rubber
# too (grip: deg it takes at rest, and once it rolls), and the paddle leaned more the further out the ball lay (dome: deg per cm; 0.1 to 0.2 in both runs, each time only just clear of 0).
SPRUNG = dict(joint=((21.0, 28.0), (.62, .85), (215.0, 120.0)), reach=22.0, rub=(.62, .51), stick=(1.34, 1.2), bus=.006, sag=(-1.1, .8), cam=.046, lean=(11.0, 5.3), dome=.17, grip=(.6, .1))


class Pretend:
    """The same, made of sim.py's arm and drawn pictures, with its own clock (faster than real time). The ball is put down by a pretend hand."""
    LATE = .118                          # s, the pretend camera's delay: what `measure` should find

    def __init__(self, colour, folder, look=True, seed=0, flip=False, reach=0.0, joint=None, dome=0.0, grip=None, **p):
        self.dome, self.grip = dome, grip                    # see SPRUNG
        self.joint, self.turn = joint and [np.array(j, float) for j in joint], np.zeros(2)      # joint: see SPRUNG; None: joints without weight, which cannot overshoot
        self.reach, self.rate, self.lift, self.up = reach, 0.0, 0.0, 0.0                    # reach: cm from the wrist's axis to the paddle's middle. A quick tilt throws the ball (27 Dec 2026)
        self.rng = np.random.default_rng(seed); self.p = {k: v[0] for k, v in sim.arms(1, self.rng, **(dict(cam=self.LATE, lost=.01, sag=(-1.2, .5)) | p)).items()}
        self.t = 0.0; self.q = np.zeros(2); self.moving = np.zeros(2, bool); self.goals = [(0.0, np.zeros(2))]; self.x = None; self.v = np.zeros(2); self.pad = see.pretend_paddle(); self.look = look
        self.back = cv2.GaussianBlur((np.random.default_rng(5).random((90, 160, 3)) * 255).astype(np.uint8), (0, 0), 4); self.back = cv2.normalize(cv2.resize(self.back, (see.W + 200, see.H + 200)), None, 20, 110, cv2.NORM_MINMAX)
        self.shots = []; self.out = (0, 0.0, None); self.n = 0; self.img = None; self.next = 0.0; self.flip = flip; self.hand = None; self.colour = colour; self.imgs = []; self.skin = 0; self.near = 0.0

    def now(self):
        return self.t

    def wait(self, t):
        while self.t < t - 1e-9:
            self.step(sim.DT)

    def step(self, dt):
        p = self.p; self.t += dt; goal = next(g for s, g in reversed(self.goals) if s <= self.t - p["bus"] or s == 0.0)
        was = self.q[0]; pull = goal - self.q + p["sag"]
        if self.joint:
            w, z, most = self.joint; v = self.turn; stuck = np.abs(pull) <= p["rub"] * p["stick"]; to = np.where(v != 0, np.sign(v), np.sign(pull)); new = v + dt * (w * w * (pull - p["rub"] * to) - 2 * z * w * v)
            self.turn = np.clip(np.where(stuck & ((v == 0) | (new * v < 0)), 0, new), -most, most); self.q = self.q + self.turn * dt
        else:
            self.moving = np.where(self.moving, np.abs(pull) > p["rub"], np.abs(pull) > p["rub"] * p["stick"])
            self.q = self.q + np.sign(pull) * np.maximum(0, np.abs(pull) - p["rub"]) * self.moving * (1 - np.exp(-dt / p["lag"]))
        r = np.deg2rad(self.q[0] - was) / dt; r = self.rate + (r - self.rate) * dt / .015; push = (r - self.rate) / dt; self.rate = r       # also while a hand holds the ball, or letting go looks like a jerk
        if self.hand:
            self.x, self.v = self.hand(self.t), np.zeros(2)
        elif self.x is not None:
            d = ROLL * (self.q + p["lean"] + self.dome * self.x) * (-1 if self.flip else 1); hold = 1.0
            if self.reach:
                g = 981 - (self.reach + self.x[0]) * push                                    # the paddle goes down with the far edge
                if g < 0 or self.up > 0:                     # in the air: nothing steers it
                    self.lift -= g * dt; self.up += self.lift * dt; hold = 0.0
                    if self.up <= 0:
                        self.up = 0.0; self.lift = -.75 * self.lift if self.lift < -8 else 0.0; self.up = 1e-6 if self.lift > 0 else 0.0
                else:
                    self.lift = 0.0; hold = g / 981
                d = d * hold + np.array([.6 * (self.reach + self.x[0]) * r * r * (hold > 0), 0])
            s = np.linalg.norm(self.v); h = ROLL * (self.grip[1] + (self.grip[0] - self.grip[1]) * np.exp(-(s / 3) ** 2)) if self.grip else ROLL * 57.3 * p["drag"]
            self.v = np.zeros(2) if s < h * dt * 1.5 and np.linalg.norm(d) < h else self.v + (d - h * (self.v / s if s > 1e-6 else d / max(np.linalg.norm(d), 1e-6))) * dt
            self.x = self.x + self.v * dt
            if np.linalg.norm(self.x) > 7.6:
                self.x = None
        if self.t >= self.next:
            self.next += 1 / 30; M = cv2.getRotationMatrix2D((see.W / 2 + 100, see.H / 2 + 100), self.q[1], 1); M[1, 2] += self.pad.f * np.tan(np.deg2rad(self.q[0]))
            b = cv2.warpAffine(self.back, M, (see.W + 200, see.H + 200))[100:100 + see.H, 100:100 + see.W]
            self.shots.append((self.t + p["cam"], see.drawn(self.pad, self.x if self.x is not None else (0, 400), self.rng, b)))
        while self.shots and self.shots[0][0] <= self.t:
            t, img = self.shots.pop(0); self.n += 1; self.img = img; self.skin = 9000 if self.hand or self.t < self.near else 900; self.out = (self.n, t, see.find(img, self.colour) if self.look else None)

    def tilt(self):
        return np.round(self.q / sim.STEP) * sim.STEP

    def send(self, goal):
        self.goals = self.goals[-12:] + [(self.t, np.round(np.asarray(goal) / sim.STEP) * sim.STEP)]

    def picture(self):
        return self.out

    @property
    def eye(self):
        return self

    def close(self):
        pass

    def beep(self, name=""):
        pass

    def speak(self, text):
        pass


def square(rows):
    """rows of numbers -> an array, short ones filled up with nan: one odd row must not cost a whole round (28 Dec 2026, 14:46)"""
    n = max((len(r) for r in rows), default=0); return np.array([[*r, *(np.nan,) * (n - len(r))] for r in rows], float).reshape(len(rows), n)


class Loop:
    """Calls `decide(k, t, tilt, picture or None)` 100 times a second; it returns the goal (deg from level). Limits every goal, writes everything down."""

    def __init__(self, world, most=MOST):
        self.most = most; self.w, self.log, self.last, self.shown, self.slow = world, [], np.zeros(2), 0, 0

    def run(self, decide, seconds):
        w = self.w; t0 = self.t0 = w.now(); k = 0; far = 0
        while (t := w.now() - t0) < seconds:
            tilt = np.array(w.tilt()); pic = w.picture(); new = pic if pic and pic[0] != self.shown and pic[1] >= t0 - .5 else None
            if new:
                self.shown = new[0]
            goal = decide(k, t, tilt, new)
            if goal is None:
                break
            goal = np.clip(np.clip(goal, self.last - JUMP, self.last + JUMP), -self.most, self.most); self.last = goal
            far = far + 1 if np.abs(goal - tilt).max() > 9 else 0
            if far > 40:
                raise Stop(f"the wrist does not follow: asked {goal.round(1)}, is at {tilt.round(1)} deg")
            w.send(goal); self.log.append([w.now() - t0, *tilt, *goal, *((new[1] - t0, *(new[2] or (np.nan,) * 3)[:3]) if new else (np.nan,) * 4)])
            nxt = max(k + 1, int((w.now() - t0) / TICK + 1e-6) + 1)      # never the same tick twice
            self.slow += nxt > k + 1; k = nxt; w.wait(t0 + k * TICK)
        return square(self.log)


def level(lean):
    """Goals that hold the paddle at `-lean` with friction and sag taken out."""
    b = Balancer(sim.load(), lean=lean)
    return lambda tilt: b.tick(tilt[None])[0]


# -- the four commands
def measure(world, say=print):
    hz = lambda t: .5 * t + .5 * t * t / 9 * .9                                         # 0.5 to 1.4 turns a second: no two moments look alike
    out = {}
    for ax, name in enumerate(("wrist flex (far edge)", "wrist roll (side)")):
        L = Loop(world); times, small = [], []

        def decide(k, t, tilt, pic):
            if pic:
                times.append(pic[1] - t00); small.append(cv2.GaussianBlur(cv2.resize(cv2.cvtColor(world.eye.img, cv2.COLOR_BGR2GRAY)[:see.H * 2 // 3], (80, 30), interpolation=cv2.INTER_AREA), (0, 0), 1.5).ravel().astype(np.float32))
            g = np.zeros(2); g[ax] = 2.5 * np.sin(2 * np.pi * hz(t)) * min(1, t, (9.5 - t) * 2); return g
        t00 = world.now(); log = L.run(decide, 9.5)
        S = np.array(small); S -= S.mean(0); pc = np.linalg.svd(S, full_matrices=False)[0][:, 0]; T = np.array(times); use = T > .6; tl, ang = log[:, 0], log[:, 1 + ax]
        lags = np.arange(0, .35, .0025); c = np.array([abs(np.corrcoef(pc[use], np.interp(T[use] - d, tl, ang))[0, 1]) for d in lags]); j = int(c.argmax())
        rub, stick, lag, bus, sag, miss = fit_joint(tl, log[:, 3 + ax], ang)
        say(f"{name}: camera {1000 * lags[j]:.0f} ms late (match {c[j]:.2f}); friction {rub:.2f} deg, lag {1000 * lag:.0f} ms, hangs {sag:+.1f} deg (fits to {miss:.2f} deg); {1000 * np.median(np.diff(tl)):.1f} ms a tick, {L.slow} late")
        out[ax] = dict(delay=float(lags[j]), match=float(c[j]), rub=rub, stick=stick, lag=lag, bus=bus, sag=sag, miss=miss)
    good = [o["delay"] for o in out.values() if o["match"] > .9]
    if not good:
        raise Stop("the picture does not follow the wrist well enough to tell the delay; is the background too dark?")
    if max(good) - min(good) > .03:
        say("the two delays differ by more than 30 ms: do not trust them, measure again")
    return dict(cam_delay=round(float(np.mean(good)), 4), joints=[out[0], out[1]])


def fit_joint(t, goal, ang, tries=1500):
    """Friction (deg), break-loose factor, lag (s), delay (s), sag (deg) that best turn the goals into the readings."""
    rng = np.random.default_rng(0); g = np.arange(t[0], t[-1], .005); G, A = np.interp(g, t, goal), np.interp(g, t, ang); mu, sd = np.array([.4, 1.2, .045, .012, 0]), np.array([.3, .2, .02, .008, 1.5])
    for r in range(4):
        P = np.clip(mu + sd * rng.normal(size=(tries // 4, 5)), [0, 1, .01, 0, -6], [2, 2, .15, .05, 6]); q = np.full(len(P), A[0]); mv = np.zeros(len(P), bool); d = np.round(P[:, 3] / .005).astype(int); err = np.zeros(len(P)); K = 1 - np.exp(-.005 / P[:, 2])
        for i in range(len(g)):
            pull = G[np.maximum(0, i - d)] - q + P[:, 4]; mv = np.where(mv, np.abs(pull) > P[:, 0], np.abs(pull) > P[:, 0] * P[:, 1]); q = q + np.sign(pull) * np.maximum(0, np.abs(pull) - P[:, 0]) * mv * K; err += (q - A[i]) ** 2
        o = np.argsort(err)[:len(P) // 10]; mu, sd = P[o].mean(0), P[o].std(0) + 1e-4; best = P[o[0]], float(np.sqrt(err[o[0]] / len(g)))
    return *(round(float(v), 4) for v in best[0]), round(best[1], 3)


def roll_by_hand(world, seconds=20):
    obs = []; hold = level((0, 0))

    def decide(k, t, tilt, pic):
        if pic and pic[2]:
            obs.append(pic[2])
        return hold(tilt)
    Loop(world).run(decide, seconds); return np.array(obs)


def wait_for_ball(world, pad, hold, L, say, limit=60):
    """Level until the ball has lain within 3 cm of the middle for 0.7 s."""
    since = [None]

    def decide(k, t, tilt, pic):
        if pic:
            x, off = pad.place(pic[2]) if pic[2] else (np.array([99, 99]), 99); ok = np.linalg.norm(x) < 4 and off < 8
            since[0] = (since[0] if since[0] is not None else t) if ok else None
            if since[0] is not None and t - since[0] > .7 and t > 1.5:      # 1.5 s: time to learn how far the wrist hangs
                return None
        return hold(tilt)
    say("waiting for the ball in the middle of the paddle"); t = world.now(); L.run(decide, limit)
    if world.now() - t >= limit:
        raise Stop("no ball came")


def tilt_test(world, pad, delay, lean, say=print):
    """Three times the ball is put in the middle. First the paddle only holds still: how the ball rolls off says how it leans, and that is
    taken out. Then 2 deg forward and back, and 2 deg to the side and back. -> as expected?, what 1 deg does (2, 2), lean (2,)"""
    parts = []; L = Loop(world); b = Balancer(sim.load(), lean=lean); lean = np.array(lean, float)      # one loop for all: a new one would forget the goals in force
    for ax in (None, 0, 1):
        wait_for_ball(world, pad, lambda t: b.tick(t[None])[0], L, say); world.beep(); n0 = len(L.log); seen = []

        def decide(k, t, tilt, pic):
            if pic and pic[2]:
                x, off = pad.place(pic[2])
                if off < 8:
                    seen.append((pic[1] - t00 - delay, *x))
                    if np.linalg.norm(x) > 5.5:
                        return None
            want = np.zeros(2)
            if ax is not None:
                want[ax] = 2 * (.3 < t <= .7) - 2 * (.7 < t <= 1.4)
            b.want = (want - lean)[None]; b.past[:] = tilt; return b.push(tilt[None])[0]
        t00 = world.now(); L.run(decide, 1.5 if ax is None else 1.9); world.beep("Pop"); log = np.array(L.log[n0:]); s = np.array(seen).reshape(-1, 3); s = s[s[:, 0] > .05]
        if len(s) < 15:
            raise Stop(f"the ball was seen in only {len(s)} pictures")
        t, q = log[:, 0], log[:, 1:3]; dt = np.gradient(t)[:, None]; two = np.cumsum(np.cumsum(q * dt, 0) * dt, 0) * ROLL        # where these tilts would have rolled it
        F = np.stack([np.interp(s[:, 0], t, two[:, 0]), np.interp(s[:, 0], t, two[:, 1])], 1); sq = ROLL * s[:, :1] ** 2 / 2; own = np.stack([np.ones(len(s)), s[:, 0]], 1)
        parts.append((F, sq, own, s[:, 1:]))
        if ax is None:
            lean = np.clip(np.linalg.lstsq(np.hstack([sq, own]), s[:, 1:] - F, rcond=None)[0][0], -4.5, 4.5); b.b[:] = lean
            say(f"first guess: it leans {lean[0]:+.1f} deg forward, {lean[1]:+.1f} deg to the left; taken out")
    A = [np.hstack([F, sq] + [own if i == j else np.zeros_like(own) for j in range(3)]) for i, (F, sq, own, _) in enumerate(parts)]; A, Y = np.vstack(A), np.vstack([p[3] for p in parts])
    C, *_ = np.linalg.lstsq(A, Y, rcond=None); G = C[:2].T; found = C[2]; miss = np.abs(A @ C - Y).mean()
    say(f"1 deg of far-edge tilt acts like {G[0, 0]:+.2f} forward, {G[1, 0]:+.2f} left; 1 deg of side tilt like {G[0, 1]:+.2f} forward, {G[1, 1]:+.2f} left. Expected about +1, 0, 0, +1. Paths fit to {miss:.2f} cm")
    say(f"the paddle leans {found[0]:+.1f} deg forward, {found[1]:+.1f} deg to the left when the arm thinks it is level")
    good = .35 < min(G[0, 0], G[1, 1]) and max(G[0, 0], G[1, 1]) < 1.8 and max(abs(G[0, 1]), abs(G[1, 0])) < .6 and np.abs(found).max() < 4.5
    return bool(good), G, found


HOLD, GLIDE, SKIN = .3, 1.5, 2300       # s in which nothing is learned yet, then s in which the ball is led to the middle; more skin than this in the picture is a hand


def go(world, pad, delay, lean, seconds, circle=0.0, say=print, tries=1, keep=None):
    """Balance, `tries` times; after a drop it waits for the ball again. -> a list of (seconds the ball stayed, kept?, rms distance from where
    it should be (cm), the log, the ball's path, lean learned); keep(n, one of these) after each.
    No cue for letting go: a finger was on the ball for all of the first two tries (27 Dec 2026), and a held ball taught the controller nonsense.
    While a hand is in the picture the arm only brakes the ball where it is and learns nothing; the clock starts when the hand has gone."""
    gains = replace(sim.load(), cam_delay=delay); b = Balancer(gains, lean=lean); L = Loop(world); done = []; learn = b.g["lean"].copy(); w = 2 * np.pi / 6
    look = lambda pic: next(((x, True) for x, off in [pad.place(pic[2])] if off < 9 and np.linalg.norm(x) < 10), (None, False)) if pic and pic[2] else (None, False)
    for n in range(1, tries + 1):
        world.speak("Put the ball in the middle, and let go when you like." if n == 1 else "Again, when you like."); say(f"try {n}: waiting for the ball")
        at, free, k0, shown = None, 0, b.k + 1, -9.0; b.g["lean"] = learn * 0

        def wait(k, t, tilt, pic):
            nonlocal at, free, shown
            x, ok = look(pic); age = world.now() - pic[1] if ok else 0.0
            if pic:
                free = free + 1 if ok and world.eye.skin < SKIN else 0
            if ok:
                at = x if at is None or t - shown > .4 else at + .15 * (x - at); shown = t
                if free >= 3 and t > .5:
                    return None
            while b.k < k0 + k - 1:                                                          # a tick was missed: the joints were about here
                b.k += 1; b.past[:, b.k % b.past.shape[1]] = tilt
            return b.tick(tilt[None], None if x is None else x[None], [ok], None if at is None else (at, np.zeros(2), np.zeros(2)), age)[0]
        t = world.now(); L.run(wait, 90)
        if world.now() - t >= 90:
            raise Stop("no ball came")
        n0 = len(L.log); path = []; seen = 0.0; k0 = b.k + 1; x0 = at.copy(); say("the hand is gone")

        def target(t):
            r = circle * np.clip((t - 5) / 5, 0, 1); c, s = np.cos(w * t), np.sin(w * t); u = np.clip((t - HOLD) / GLIDE, 0, 1); e = 1 - u * u * (3 - 2 * u); de = -6 * u * (1 - u) / GLIDE
            return r * np.array([c, s]) + x0 * e, r * w * np.array([-s, c]) + x0 * de, -r * w * w * np.array([c, s])

        def decide(k, t, tilt, pic):
            nonlocal seen
            x, ok = look(pic); age = 0.0
            if ok:
                age, seen = world.now() - pic[1], t; path.append((t, *x, *target(t - delay)[0], world.eye.skin))
            if t - seen > .7:
                return None
            while b.k < k0 + k - 1:
                b.k += 1; b.past[:, b.k % b.past.shape[1]] = tilt
            b.g["lean"] = learn * (t > HOLD)
            return b.tick(tilt[None], None if x is None else x[None], [ok], target(t), age)[0]
        L.run(decide, seconds); p = np.array(path).reshape(-1, 6); stayed = seen; kept = stayed > seconds - .8; steady = p[p[:, 0] > 3]
        rms = float(np.sqrt(((steady[:, 1:3] - steady[:, 3:5]) ** 2).sum(1).mean())) if len(steady) else float("nan"); touched = float((p[:, 5] > SKIN).mean()) if len(p) else 0.0
        say(f"try {n}: {'KEPT' if kept else 'dropped'} after {stayed:.1f} s; {rms:.2f} cm (rms) from its place after the first 3 s; lean learned {b.b[0].round(2)} deg; a hand in {touched:.0%} of the pictures; {1 / max(np.median(np.diff(p[:, 0])), 1e-3) if len(p) > 1 else 0:.0f} pictures/s; late ticks {L.slow}")
        world.speak(f"Kept for {seconds:.0f} seconds." if kept else f"Dropped after {stayed:.0f} seconds."); done.append((stayed, kept, rms, np.array(L.log[n0:]), p, b.b[0].copy()))
        if keep:
            keep(n, done[-1])
        if stayed < 6:                                                                       # too short to have learned the lean
            b.b[:] = lean
        else:
            lean = b.b[0].copy()
    return done


def look(world_free=True):
    """One picture of the empty paddle: where it lies now and how it leans. The arm is not touched. Needs shape.json (this paddle's outline, and
    one pose whose lean a rolling ball has measured)."""
    d = json.loads((HERE / "shape.json").read_text()); sh = see.Shape(*(d[k] for k in ("f", "a", "b", "e"))); e = see.Eye(); e.start(); time.sleep(1.5); img, skin = e.img.copy(), e.skin; e.stop(); c = see.outline(img)
    if c is None or skin > SKIN:
        raise Stop("the paddle is not free to be seen: ball and hands away")
    x, off = sh.fit(c, d["pose"]); pad, ref = sh.paddle(x), sh.paddle(d["pose"]); more = see.lean_change(ref, pad); return pad, np.array(d["lean"]) + more, off, x


def main():
    a = sys.argv[1:]; cmd = a[0] if a else ""; opt = lambda k, d: type(d)(a[a.index(k) + 1]) if k in a else d
    if cmd == "look":
        try:
            pad, lean, off, x = look()
        except Stop as e:
            sys.exit(f"stopped: {e}")
        print(f"outline fits to {off:.2f} px; pose {x.round(1)}; the paddle leans {lean[0]:+.1f} deg forward, {lean[1]:+.1f} deg to the left (good to about 1 deg)"); fine = off < .8 and np.abs(lean).max() < 4.5
        if fine:
            pad.save(facts=dict(made_from="outline")); facts(lean=lean.round(2).tolist())
        print("saved" if fine else "NOT saved: too much lean, or the outline does not fit"); sys.exit(0 if fine else 1)
    if cmd not in ("measure", "calibrate", "tilt", "go"):
        sys.exit(__doc__)
    pretend = "--pretend" in a
    if not pretend and "--i-may-move-the-arm" not in a:
        sys.exit("this moves the arm: add --i-may-move-the-arm once Felix has said yes and the table is clear")
    if pretend:
        sys.exit("the pretend run is in check.py")
    d = facts(); colour = opt("--ball", "orange"); lean = np.array(d.get("lean", [0.0, 0.0]))
    if cmd in ("tilt", "go") and "cam_delay" not in d:
        sys.exit("run `balance.py measure` first")
    if cmd == "go" and not d.get("tilt_ok"):
        sys.exit("run `balance.py tilt` first: it proves that the ball rolls the way the program thinks")
    pad = see.Paddle.load() if cmd in ("tilt", "go") else None; colour = pad.colour if pad else colour
    folder = HERE / "runs" / f"{time.strftime('%m%d_%H%M%S')}_{cmd}"; folder.mkdir(parents=True); world = None
    try:
        world = Real(colour, folder, look=cmd != "measure"); world.eye.box = pad and pad.box()
        if cmd == "measure":
            r = measure(world); facts(**r, tilt_ok=False)
        elif cmd == "calibrate":
            world.give = 10.0                                # a finger on the paddle pushes the arm a little
            print("Roll the ball all over the paddle and twice round the rim, pushing from the FAR side so the camera sees it. Go!"); world.beep(); obs = roll_by_hand(world); world.beep("Glass"); np.save(folder / "seen.npy", obs)
            pad, f = see.calibrate(obs, colour); print(f); pad.save(facts={k: float(v) for k, v in f.items()}); facts(tilt_ok=False)
        elif cmd == "tilt":
            ok, G, found = tilt_test(world, pad, d["cam_delay"], lean); facts(tilt_ok=ok, acts=G.round(3).tolist(), **(dict(lean=found.round(2).tolist()) if ok else {})); print("GOOD: ready for `go`" if ok else "NOT AS EXPECTED: do not balance yet")
        else:
            def keep(n, one):                                    # at once: a stop in try 3 lost the logs of tries 1 and 2
                stayed, kept, rms, log, path, learned = one; np.savez(folder / f"log{n}.npz", log=log, path=path)
                (folder / f"result{n}.json").write_text(json.dumps(dict(stayed_s=round(stayed, 2), kept=bool(kept), rms_cm=round(rms, 3), asked_s=opt("--seconds", 60.0), circle=opt("--circle", 0.0), lean=learned.round(3).tolist(), gains=vars(sim.load()), cam_delay=d["cam_delay"]), indent=1))
            go(world, pad, d["cam_delay"], lean, opt("--seconds", 60.0), opt("--circle", 0.0), tries=opt("--tries", 1), keep=keep)
        print("written to", folder)
    except (Stop, KeyboardInterrupt, ValueError, RuntimeError, OSError) as e:
        print(f"\nstopped: {e or 'by hand'}. " + ("The paddle goes level and the arm holds." if world else "The arm holds where it is.")); sys.exit(1)
    finally:
        if world:
            world.close()


if __name__ == "__main__":
    main()
