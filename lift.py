"""Can the elbow lift the paddle, so that the wrist has less to lift and more to steer? A test WITHOUT a ball, about 30 s:

    source ~/so101/config.sh
    $PY lift.py go --i-may-move-the-arm      # two slow lifts of 0.5 cm, then nine strokes from 10 to 25 cm/s. Hands and ball away
    $PY lift.py test                         # the whole program on a pretend arm, with things going wrong. No port, no camera, no voice
    $PY lift.py runs/<folder>                # the numbers of a round again

Why the elbow, and why the paddle may tilt: lifting it level needs two joints that turn against each other (4.3 deg per cm for elbow and wrist, 5.6 for shoulder
and elbow). At 20 to 25 cm/s that asks more of the elbow's motor than it has. The elbow by itself needs 1.6 deg per cm, because it turns 35 cm behind the paddle's
middle and the wrist only 22: the paddle tilts 1.6 deg per cm in place of 2.6. Ways tried here: `elbow` alone, and `both` (elbow and wrist the same angle, 2.0 deg per cm).
What it should tell: how late and how slow the elbow is (nobody has measured that), and how far the shoulder gives when the elbow pushes.

Stops: all of balance.py's (heat, a joint that does not follow, an arm that is pushed, motors that do not answer), and: paddle more than 3 cm from where it started, a
stroke so big that faster ones would pass 3 cm, a joint 5 deg behind its goal for 0.2 s, a lift of which too little arrived. However it ends, the arm holds still where it is, motors on.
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
import kin  # noqa: E402
import rig  # noqa: E402
from bounce import along, stroke  # noqa: E402

FLAG = "--i-may-move-the-arm"
MOVES = ("shoulder_lift", "elbow_flex", "wrist_flex")        # what is read and logged. The shoulder only holds; it is watched because the elbow pushes against it
WAYS = dict(elbow=(0.0, 1.0, 0.0), both=(0.0, 1.0, 1.0))     # which joints lift, and in what proportion of degrees
SLOW = (("elbow", .5), ("both", .5))                         # cm, 1 s up and 1 s down
STROKES = (("elbow", 10), ("elbow", 15), ("elbow", 20), ("elbow", 25), ("elbow", 25), ("both", 15), ("both", 20), ("both", 25), ("both", 25))      # cm/s of the paddle's middle
FIRST, EVERY, WIND, BACK, EASE = 2.5, 1.5, .22, .30, -300.0  # s before anything moves, s from stroke to stroke, s of a stroke (one bounce at 6 cm), s back to level, cm/s2 at the end of the stroke
FAR = 3.0                                                    # cm: no goal asks for more, and the paddle being further off for 3 readings stops it
NEARLY = 2.6                                                 # cm: a stroke that can be expected to get further than this is made smaller
MOST = 8.0                                                   # deg from level for any joint's goal
BEHIND, LONG = 5.0, .2                                       # deg behind the goal, for this many s: it does not follow
LEAST = dict(slow=.4, stroke=.4)                             # share of the way a lifting joint must have done, or it does not follow
ASTRAY = 1.2                                                 # deg off level a second after a lift: it does not follow either
PATIENT = 4.5                                                # deg: how far a goal may creep on, in the slow lifts and between strokes, to get a joint past its friction. On the arm 2.5 was not enough: the elbow went up at once and did not come down with its goal 3.1 deg below it
REACH = 22.0                                                 # cm from the wrist's axis to the paddle's middle
LEAD = .030                                                  # s the goals run ahead. The wrist showed 20 to 50 ms, the elbow is not known: what is wrong here shows as "late"
JOINT = dict(shoulder_lift=(19.0, .47, .5), elbow_flex=(17.5, .45, .6), wrist_flex=(23.0, .6, .7))      # spring rad/s, damping, friction deg. Wrist: fitted to its logs. Elbow: worked out from the motor's stiffness and the arm's weight, not measured
PUSH = np.array([JOINT[j] for j in MOVES])


def paddle(deg):
    """(..., 5) joint degrees -> paddle's middle (cm forward, left, up), fingers' pitch (deg, + = far edge down)"""
    T = kin.tip_transform(deg); past = REACH - 15.9          # the fingertips are 15.9 cm from the wrist's axis
    return T[..., :3, 3] * 100 + past * T[..., :3, 2], kin.fk(deg)[0][..., 2]


def per_cm(deg, way):
    """deg of each of MOVES that lift the paddle's middle by 1 cm in this pose"""
    h = .5; up = []
    for i in (1, 2, 3):
        a, b = np.array(deg[:5], float), np.array(deg[:5], float); a[i] += h; b[i] -= h; up.append((paddle(a)[0][2] - paddle(b)[0][2]) / (2 * h))
    w = np.array(WAYS[way]); return w / (np.array(up) @ w), np.array(up)


class Lifter(B.Real):
    """balance.Real, but it moves the elbow and the wrist's flex joint. `tilt` and goals: deg of MOVES from where the arm held level."""

    def __init__(self, folder):
        super().__init__("orange", folder, look=False); self.give = 10.0; self.start5 = np.array(self.at0[:5], float); self.seen = np.zeros(3); self.far = 0
        self.rest = {j: self.home[j] - kin.MID[j] - self.at0[i] * kin.K for i, j in enumerate(kin.ARM)}      # raw: how far above its place each goal has to be to hold the weight
        self.z0 = paddle(self.start5)[0][2]; self.room = {j: [v - self.home[j] for v in self.ends(j)] for j in MOVES}

    def now(self):
        return time.perf_counter()                          # balance.Real's own is tied to the real clock; the test has another

    @staticmethod
    def ends(j):
        lo, hi = kin.limits(j); return kin.MID[j] + lo * kin.K, kin.MID[j] + hi * kin.K

    def tilt(self):
        """as in balance.Real, with the same stops, but it gives the three joints"""
        try:
            d = kin.to_deg({j: int(v) for j, v in self.arm.bus.sync_read("Present_Position", normalize=False).items()}); self.bad = 0
        except Exception:  # noqa: BLE001
            self.bad += 1
            if self.bad > 10:
                raise B.Stop("the motors do not answer") from None
            return self.seen
        now = (d - self.at0)[1:4]
        if np.abs(now - self.seen).max() > 6 and self.odd < 2:          # a wrong reading, unless it stays
            self.odd += 1; return self.seen
        self.odd = 0; moved = np.abs(d[:3] - self.at0[:3]); self.pushed = self.pushed + 1 if moved.max() > self.give else 0
        if self.pushed > 20:
            raise B.Stop(f"the arm was pushed: {dict(zip(kin.ARM, moved.round(1)))} deg")
        up = paddle(self.start5 + [0, *now, 0])[0][2] - self.z0; self.far = self.far + 1 if abs(up) > FAR else 0
        if self.far >= 3:
            raise B.Stop(f"the paddle is {up:+.1f} cm from level, more than {FAR:.0f}")
        self.seen = now; return now

    def send(self, goal):
        g = {j: round(self.home[j] + float(np.clip(v * kin.K, *self.room[j]))) for j, v in zip(MOVES, goal)}
        try:
            self.arm.write(g); self.arm.goal.update(g)
        except Exception:  # noqa: BLE001  one lost packet
            pass
        if self.now() - self.checked > 2:
            self.checked = self.now(); hot = self.arm.hot()
            if hot:
                raise B.Stop(f"motors too hot: {hot} C. They stay on, or the paddle would fall: HOLD THE PADDLE, then `rig.py release` and `rig.py park` at once")

    def picture(self):
        return None

    def hold(self):
        """Still, where it is now: each goal goes to the joint's place plus what it needed to carry the weight. The jaws keep their squeeze."""
        for _ in range(5):
            try:
                now = rig.middle([self.arm.P.read_pose(self.arm.bus) for _ in range(3)]); g = {}
                for j in kin.ARM:
                    lo, hi = self.ends(j); g[j] = round(min(max(now[j] + self.rest[j], lo), hi))
                self.arm.write(g, 3); self.arm.goal.update(g); return True
            except Exception as e:  # noqa: BLE001
                why = e; time.sleep(.02)
        print("the motors did not answer; they keep the last goal, at most 3 cm from level:", why); return False

    def close(self, still=False):
        """still: the round ended by itself at level, nothing to do. Otherwise hold where it is. The motors stay on either way."""
        try:
            if not still and self.hold():
                time.sleep(.4)
            print("temperatures:", self.arm.temps())
        except Exception as e:  # noqa: BLE001
            print("no temperatures:", e)
        finally:
            self.arm.close(); self.eye.stop(); self.scene.stop(); self.voice.todo.put(None); self.voice.join(timeout=8)


def programme(rates):
    """-> what will happen: a list of lifts, each with its pieces [(from s, to s, curve in cm)]. rates: way -> deg per cm"""
    out, t = [], FIRST
    for way, cm in SLOW:
        out.append(dict(kind="slow", way=way, asked=cm, begins=t, ends=t + 1.0, over=t + 2.5, parts=[(t, t + 1, stroke(0, 0, 0, cm, 0, 0, 1.0)), (t + 1, t + 1.5, (cm, 0, 0, 0, 0, 0)), (t + 1.5, t + 2.5, stroke(cm, 0, 0, 0, 0, 0, 1.0))])); t += 3.2
    for way, v in STROKES:
        e = t + WIND; out.append(dict(kind="stroke", way=way, asked=v, begins=t, ends=e, over=e + BACK, parts=[(t, e, stroke(0, 0, 0, 0, v, EASE, WIND)), (e, e + BACK, stroke(0, v, EASE, 0, 0, 0, BACK))])); t += EVERY
    return [o | dict(rate=[float(x) for x in rates[o["way"]]]) for o in out]


def plan(todo, t):
    """height (cm), speed, acceleration wanted at t, and the lift it belongs to"""
    for o in todo:
        for a, b, c in o["parts"]:
            if a <= t < b:
                return (*along(c, t - a), o)
    return 0.0, 0.0, 0.0, None


def lifts(world, L, todo):
    """Runs the programme; stops when a lifting joint does not follow. While it is slow or waits, the goals of elbow and wrist creep on until the joints are where they should be (PATIENT at most),
    so friction cannot swallow a small lift. How far they had to creep says how much a joint rubs, and the strokes push that much."""
    up = per_cm(world.start5, "elbow")[1]; way = np.array(todo[0]["rate"]); waiting, home = list(todo), []; trail = []; slow, creep = np.zeros(3), np.zeros(3); w, d, rub = PUSH.T.copy(); found = np.zeros(3)

    def decide(k, t, now, pic):
        nonlocal way, slow, creep
        z, v, a, o = plan(todo, t + LEAD); way = np.array(o["rate"]) if o else way; r = way; fast = o is not None and o["kind"] == "stroke"
        creep = np.zeros(3) if fast else np.clip(creep + 8 * B.TICK * (z * r - now), -PATIENT, PATIENT) * WAYS["both"]
        g = z * r + (2 * d / w * v * r + a * r / w ** 2 + rub * np.tanh(v * r / .25) if fast else creep); g = g * min(1.0, FAR / max(abs(g @ up), 1e-9))        # what the goals ask for is never more than 3 cm from level either
        trail.append((t, *now, *L.last)); slow = np.where(np.abs(L.last - now) > BEHIND, slow + B.TICK, 0.0)
        if slow.max() > LONG:
            j = int(slow.argmax()); raise B.Stop(f"{MOVES[j]} does not follow: asked {L.last[j]:+.1f}, is at {now[j]:+.1f} deg")
        if home and t > home[0]:
            home.pop(0); j = int(np.abs(now[1:]).argmax()) + 1
            if abs(now[j]) > ASTRAY:
                raise B.Stop(f"{MOVES[j]} does not follow: it should be back at level and is {now[j]:+.1f} deg off")
        if waiting and t > waiting[0]["over"] + (.5 if waiting[0]["kind"] == "slow" else .12):
            o = waiting.pop(0); T = np.array([x for x in trail if x[0] > o["begins"] - .1]); trail[:] = trail[-40:]; home.append(o["over"] + (.6 if o["kind"] == "slow" else .8))
            ask = np.ptp([plan([o], s)[0] for s in np.linspace(o["begins"], o["over"] - 1e-6, 200)])
            for i, r in enumerate(o["rate"]):
                if r and np.ptp(T[:, 1 + i]) < LEAST[o["kind"]] * abs(r) * ask:
                    raise B.Stop(f"{MOVES[i]} does not follow: did {np.ptp(T[:, 1 + i]):.1f} of {abs(r) * ask:.1f} deg in the {o['kind']} lift")
                if r and o["kind"] == "slow":                 # from pulling it up to letting it down the goal has to cross the friction twice; .8: and goes a little too far
                    found[i] = max(found[i], np.ptp(T[:, 4 + i] - T[:, 1 + i]) / 2); rub[i] = np.clip(.8 * found[i], .3, 2.5); o.setdefault("rubs", {})[MOVES[i]] = float(rub[i])
            o["done"] = True
            if o["kind"] == "stroke" and waiting:             # each stroke tells how far the next, faster one would get
                nxt = waiting[0]; got = np.abs(T[:, 1:4] @ up).max(); less = NEARLY / max(got * max(1.0, nxt["asked"] / o["asked"]), NEARLY)
                if less < .6:
                    raise B.Stop(f"the paddle got {got:.1f} cm from level at {o['asked']} cm/s: the arm swings too much for faster strokes")
                nxt["asked"] = round(nxt["asked"] * less, 1); nxt["parts"] = [(a, b, tuple(less * x for x in c)) for a, b, c in nxt["parts"]]
        return None if not waiting and not home else np.clip(g, -MOST, MOST)
    L.run(decide, todo[-1]["over"] + 1.0)


def rows(log, todo, start5):
    """-> one row per stroke done: way, asked cm/s, done at the planned moment, fastest, ms the whole stroke came late, deg the joints tilted the paddle at that moment, most deg off level on the
    way, ms late of the elbow and the wrist by themselves, deg the shoulder gave"""
    t = log[:, 0]; q = np.repeat(np.asarray(start5, float)[None], len(t), 0); q[:, 1:4] += log[:, 1:4]; place, pitch = paddle(q); z = place[:, 2]; out = []
    fine = lambda y: np.gradient(np.convolve(np.pad(y, 2, "edge"), np.ones(5) / 5, "valid"), t); vz = fine(z)

    def late(T, y, want):
        """ms by which y has to be moved to look most like the plan"""
        s = np.arange(-.05, .2, .0025); hit = []
        for d in s:
            w = np.interp(T - d, G, want); hit.append(np.corrcoef(w, y)[0, 1] if np.std(y) > 1e-6 else -1)
        return 1000 * s[int(np.argmax(hit))]
    for o in todo:
        if o["kind"] != "stroke" or not o.get("done"):
            continue
        e = o["ends"]; m = (t > o["begins"] - .02) & (t < o["over"] + .15); near = (t > e - .15) & (t < e + .15); before = (t > o["begins"] - .25) & (t < o["begins"])
        G = np.arange(o["begins"] - .3, o["over"] + .4, .0025); want = np.array([plan([o], s)[1] for s in G]); own = [late(t[m], np.sign(r) * fine(log[:, 2 + i])[m], want) if r else np.nan for i, r in enumerate(o["rate"][1:])]
        level = pitch[before].mean(); out.append((o["way"], o["asked"], np.interp(e, t, vz), vz[near].max(), late(t[m], vz[m], want), np.interp(e, t, pitch) - level, np.abs(pitch[m] - level).max(), *own, np.ptp(log[m, 1])))
    return out


def report(folder, say=print):
    folder = Path(folder); d = json.loads((folder / "lift.json").read_text()); log = np.load(folder / "log.npz")["log"].reshape(-1, 11)
    if d["load"]:
        say("holding still, each motor gives about " + ", ".join(f"{j} {v:.0%}" for j, v in d["load"].items()) + " of its strength (from how far it hangs)")
    when = lambda ms: f"{abs(ms):.0f} ms {'late' if ms >= 0 else 'early'}"; R = rows(log, d["todo"], d["start"]) if len(log) > 50 else []
    rubs = {j: v for o in d["todo"] for j, v in o.get("rubs", {}).items()}
    if rubs:
        say("friction, from the slow lifts: " + ", ".join(f"{j} {v:.1f} deg of goal" for j, v in rubs.items()))
    for way, v, done, most, late, off, tilt, elbow, wrist, give in R:
        say(f"{way:5s} asked {v:2.0f} cm/s: {done:3.0f} at the planned moment, fastest {most:3.0f}; {when(late)} (" + ", ".join(f"{n} {when(x)}" for n, x in (("elbow", elbow), ("wrist", wrist)) if x == x) + f"); {off:+.1f} deg off level then, {tilt:.1f} at most on the way; shoulder gave {give:.1f} deg")
    for way in WAYS:
        r = [x for x in R if x[0] == way and x[1] >= 20]
        if r:
            short, late, off = max(x[1] - x[2] for x in r), max(abs(x[4]) for x in r), max(abs(x[5]) for x in r); fine = short <= 5 and late <= 25 and off <= 1.5
            say(f"{way}, 20 cm/s and more, the worst: {max(short, 0):.0f} cm/s short, {late:.0f} ms from the planned time, {off:.1f} deg off level. Proposed marks: 5 cm/s, 25 ms, 1.5 deg: " + ("met" if fine else "NOT met"))
    say("The encoders do not see the paddle nod in the grip: look at wrist.mp4 for that."); return R


def warn(text):
    """said to the end before anything moves; no voice, no movement"""
    print(text); subprocess.run(["say", "-r", "190", text], check=True, timeout=20)


def go(where=None):
    """-> did it get through?"""
    for sig in (signal.SIGINT, signal.SIGTERM):              # started in the background, Python would not hear a Ctrl-C
        signal.signal(sig, signal.default_int_handler)
    folder = Path(where or B.HERE / "runs") / f"{time.strftime('%m%d_%H%M%S')}_lift"; folder.mkdir(parents=True); world = L = None; todo = []; load = {}; fine = False
    try:
        warn("Careful. The arm goes level, and then lifts the paddle eleven times. No ball. Hands away, please."); world = Lifter(folder)
        todo = programme({w: per_cm(world.start5, w)[0] for w in WAYS}); load = {j: abs(world.rest[j]) / kin.K * .0927 for j in MOVES}      # P gain 32: 10.8 deg of error is full strength
        world.voice.put("say", "Lifting now."); L = B.Loop(world, MOST); L.last = np.zeros(3); lifts(world, L, todo); fine = True
    except KeyboardInterrupt:
        print("\nstopped by hand. The arm holds where it is.")
    except Exception as e:  # noqa: BLE001  whatever it is: hold still, keep the log
        print(f"\nstopped: {type(e).__name__ if not isinstance(e, B.Stop) else ''} {e}. The arm holds where it is.")
    finally:
        for sig in (signal.SIGINT, signal.SIGTERM):          # a second Ctrl-C must not interrupt the holding
            signal.signal(sig, signal.SIG_IGN)
        try:
            if world:
                world.close(still=fine)
        finally:
            np.savez(folder / "log.npz", log=np.array(L.log) if L else np.zeros((0, 11))); (folder / "lift.json").write_text(json.dumps(dict(todo=todo, load=load, start=[float(x) for x in world.start5] if world else [0.0] * 5, through=fine)))
            for sig in (signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, signal.default_int_handler)
    if L and len(L.log) > 50:
        report(folder)
    print("films and log in", folder)
    if world:
        print("The arm is still holding and warming up. When you stop: $PY rig.py rest --i-may-move-the-arm")
    return fine


# -- the pretend arm
class Clock:
    """stands in for `time`: sleeping moves the pretend motors on"""
    strftime = staticmethod(time.strftime)

    def __init__(self):
        self.t = 100.0; self.arm = None

    def perf_counter(self):
        return self.t
    time = perf_counter

    def sleep(self, s):
        end = self.t + max(s, 0)
        while self.t < end - 1e-9:
            self.t += .001; self.arm and self.arm.step(.001)


class Motors:
    """Six motors on made-up wires, in place of the real bus. Shoulder, elbow and wrist: a motor of stiffness 15.6 Nm/rad (P gain 32), 2.94 Nm at most, .8 Nm s/rad of drag, on its rotor and
    the arm's weight (published masses of the SO-101's parts, 45 g of camera, 170 g of paddle), 25 ms late. This gives the wrist's measured swing; for the elbow it is a guess."""
    M = np.array([[.016, .019, .010], [.019, .030, .015], [.010, .015, .008]]) + .021 * np.eye(3); PULL = np.array([.503, 1.092, .479])      # kg m2; Nm by which the weight turns each joint down

    def __init__(self, clock, dead=.025, soft=1.0, temp=40, drag=.8):
        self.c, self.dead, self.k, self.drag, self.began = clock, dead, 15.6 / soft, drag, 1e9; clock.arm = self; home = kin.to_raw([*kin.solve(*rig.POSE, 0.0), rig.ROLL_LEVEL], kin.ARM); self.goal = {**home, "gripper": 1655}; self.fast = dict(self.goal)
        self.q = kin.to_deg(self.goal).astype(float); self.q[1:4] += np.rad2deg(self.PULL / self.k); self.v = np.zeros(3); self.line = [(0.0, dict(self.goal))]; self.temp = temp; self.calls, self.sent, self.path = [], [], []; self.stuck = {}; self.push = np.zeros(6); self.deaf = 0; self.wrong = None; self.reads = 0; self.on = []; self.rub = np.array([.1, .15, .15])

    def step(self, dt):
        t = self.c.t
        for f in self.on:
            f(self)
        while len(self.line) > 1 and self.line[1][0] <= t - self.dead:
            self.line.pop(0)
        g = kin.to_deg(self.line[0][1]); err = np.deg2rad(g[1:4] - self.q[1:4]); rub = self.rub; motor = np.clip(self.k * err, -2.94, 2.94); drive = motor + self.PULL - self.drag * self.v; block = np.array([j in self.stuck and t >= self.began + self.stuck[j] for j in MOVES]); self.v[block] = 0; free = (self.v != 0) & ~block; a = np.zeros(3)
        for _ in range(3):                                   # friction holds a resting joint until its own motor and the push of the others together are too much for it
            a[:] = 0; side = np.where(self.v != 0, np.sign(self.v), np.sign(drive - self.M @ a))
            if free.any():
                k = np.ix_(free, free); a[free] = np.linalg.solve(self.M[k], (drive - rub * side)[free])
            loose = ~free & ~block & (np.abs(drive - self.M @ a) > rub * 1.15)
            if not loose.any():
                break
            free |= loose
        new = self.v + a * dt; self.v = np.where(new * self.v < 0, 0.0, new)
        self.q[1:4] += np.rad2deg(self.v) * dt
        for i in (0, 4):
            self.q[i] += (g[i] - self.q[i]) * dt / .05
        self.path.append((t, *(self.q + self.push)[:5]))

    def sync_read(self, what, motors=None, *, normalize=True, num_retry=0):
        self.c.sleep(.001); js = motors or kin.JOINTS
        if self.deaf and self.c.t > self.began + self.deaf:
            raise ConnectionError("no answer")
        if what != "Present_Position":
            return {j: {"Torque_Enable": 1, "Goal_Position": self.goal[j], "Present_Temperature": self.temp, "P_Coefficient": 32}[what] for j in js}
        self.reads += 1; r = {j: int(round(kin.MID[j] + v * kin.K)) for j, v in zip(kin.JOINTS, self.q + self.push)}; r["gripper"] = 1700
        if self.wrong and self.reads % self.wrong[0] == 0:
            r[self.wrong[1]] = 900
        return {j: r[j] for j in js}

    def sync_write(self, what, v, *, normalize=True, num_retry=0):
        assert what == "Goal_Position", what
        if self.deaf and self.c.t > self.began + self.deaf:
            raise ConnectionError("no answer")
        self.goal.update({j: int(x) for j, x in v.items()}); self.line.append((self.c.t, dict(self.goal))); self.sent.append((self.c.t, dict(self.goal)))

    enable_torque = lambda self, *a, **k: self.calls.append("on")
    disable_torque = lambda self, *a, **k: self.calls.append("OFF")
    disconnect = lambda self, disable_torque=True: self.calls.append("OFF" if disable_torque else "closed")


def test():
    """the whole program, `go` included, on the pretend arm"""
    import contextlib
    import io
    import os
    import queue
    import tempfile
    import types
    global time, warn, lifts
    real = time, warn, lifts, B.time, rig.time, B.see.Eye, B.Voice, signal.signal; fails = []; said = []; there = [True]
    core, park = types.ModuleType("so101_core"), types.ModuleType("so101_core.park"); core.park = park; sys.modules["so101_core"], sys.modules["so101_core.park"] = core, park; os.environ["FOLLOWER_PORT"] = "/dev/none"
    park.read_pose = lambda bus: {j: int(v) for j, v in bus.sync_read("Present_Position", normalize=False, num_retry=3).items()}

    class NoCamera:
        def __init__(self, *a, **k):
            self.out = (1, time.perf_counter(), None) if there[0] else None
        start = stop = lambda self: None

    class Mute:
        def __init__(self):
            self.todo = queue.Queue()
        put = lambda self, *a, **k: None
        join = lambda self, timeout=0: None
    B.see.Eye, B.Voice = NoCamera, Mute; signal.signal = lambda *a: None

    def must(what, ok, more=""):
        print("ok  " if ok else "FAIL", what, more); ok or fails.append(what)

    def ride(**k):
        """one run -> the motors, what it printed, its folder, through?"""
        global time, warn, lifts
        clock = Clock(); hooks = k.pop("on", []); extra = {n: k.pop(n) for n in ("stuck", "wrong", "deaf", "rub") if n in k}; m = Motors(clock, **k); m.on = hooks; [setattr(m, a, b) for a, b in extra.items()]; park.connect = lambda port: m
        time = B.time = rig.time = clock; said.clear(); warn = lambda text: (said.append((len(m.sent), clock.t)), clock.sleep(5)); out = io.StringIO()

        def lifts(*a):
            m.began = clock.t; real[2](*a)
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(out):
            ok = go(d); f = next(Path(d).iterdir()); log = np.load(f / "log.npz")["log"]; r = rows(log, json.loads((f / "lift.json").read_text())["todo"], json.loads((f / "lift.json").read_text())["start"]) if len(log) > 50 else []
        m.took = clock.t - 105; m.log = log; clock.sleep(1.5); return m, out.getvalue(), r, ok

    def looks(m, t0=None):
        """cm the paddle got from level during the lifts, deg a tick at most, cm the goals ask for at most, cm it moved in the last second"""
        P = np.array(m.path); z = paddle(P[:, 1:6])[0][:, 2]; T = P[:, 0]; begin = min(m.began, T[-1] - 1.5); far = np.abs(z[T > begin] - np.interp(begin, T, z)).max()
        G = m.log[:, 4:7] if len(m.log) else np.zeros((1, 3)); jump = np.abs(np.diff(G, axis=0)).max() if len(G) > 1 else 0.0; up = per_cm(P[0, 1:6], "elbow")[1]; return far, jump, np.abs(G @ up).max(), np.ptp(z[T > T[-1] - 1.0])
    kept = lambda m: "OFF" not in m.calls and m.calls[-1:] == ["closed"]

    def raised(f):
        try:
            f(); return ""
        except SystemExit as e:
            return str(e)
    argv = sys.argv
    try:
        park.connect = lambda port: must("nothing opens the port", False); sys.argv = ["lift.py", "go"]; must("without the flag it refuses", FLAG in raised(main)); sys.argv = argv

        m, text, r, ok = ride(); far, jump, ask, still = looks(m); slow = m.took
        must("goes through, eleven lifts", ok and len(r) == 9, f"{m.took:.0f} s in all"); must("warned before the first goal", said and said[0][0] == 0)
        must("paddle stays within 3 cm, goals too", far < FAR and ask <= FAR + .05, f"paddle {far:.1f} cm, goals {ask:.1f} cm"); must("goals change by 2 deg a tick at most", jump <= B.JUMP + 1e-6, f"{jump:.2f} deg")
        must("shoulder, base, roll and jaws keep their goals", all(len({g[j] for t, g in m.sent if t > m.sent[-1][0] - 15}) == 1 for j in ("shoulder_pan", "shoulder_lift", "wrist_roll", "gripper")))
        must("level and still at the end, motors on", kept(m) and still < .05 and np.abs(m.log[-1, 1:4]).max() < 1.0, f"moved {still:.2f} cm in the last second")
        must("report: every stroke rises, none absurd", all(x[2] > .5 * x[1] and -40 < x[4] < 80 for x in r), "done at the planned moment " + " ".join(f"{x[2]:.0f}/{x[1]:.0f}" for x in r)); print("     " + "\n     ".join(l for l in text.splitlines() if "asked" in l or "holding still" in l or "and more" in l or "friction" in l))

        for name, k in (("an elbow that is later and weaker", dict(soft=1.3, dead=.045)), ("an arm that swings more", dict(drag=.4, soft=.8, dead=.045)), ("three times the friction", dict(rub=np.array([.3, .45, .45]))), ("an elbow that rubs like the real one", dict(rub=np.array([.3, .7, .2])))):
            m, text, r, ok = ride(**k); far, jump, ask, still = looks(m); must(name + ": still within the limits", ok and far < FAR and ask <= FAR + .05 and jump <= B.JUMP + 1e-6 and kept(m) and still < .05, f"{far:.1f} cm at most; 25 cm/s strokes did " + " ".join(f"{x[2]:.0f}" for x in r if x[1] > 22) + f", {np.median([x[4] for x in r]):+.0f} ms, shoulder gave {max(x[9] for x in r):.1f} deg" if ok else next((l for l in text.splitlines() if "stopped" in l), text[-300:]))
        for name, k in (("an elbow that rubs more still", dict(rub=np.array([.3, .85, .3]))), ("an arm with hardly any damping", dict(drag=.2, soft=.8, dead=.05, rub=np.array([.03, .05, .05]))), ("the same, stiffer", dict(drag=.2, soft=.6, dead=.04, rub=np.array([.03, .05, .05])))):
            m, text, r, ok = ride(**k); far, jump, ask, still = looks(m); must(name + ": never more than 3 cm, whether it gets through or not", far < FAR and kept(m) and still < .1, f"{far:.1f} cm; " + ("got through" if ok else next((l for l in text.splitlines() if "stopped" in l), "")))
        got = [x[4] for x in ride(dead=.025)[2]], [x[4] for x in ride(dead=.055)[2]]; more = np.median(got[1]) - np.median(got[0]); must("motors 30 ms later show as about 30 ms later in the report", 20 < more < 40, f"{more:+.0f} ms")

        fifth = FIRST + 6.4 + 4 * EVERY
        for name, j, at in (("elbow stuck from the start", "elbow_flex", 0), ("elbow jams in the middle of the fifth stroke", "elbow_flex", fifth + .12), ("wrist jams in the middle of the last stroke", "wrist_flex", fifth + 4 * EVERY + .1)):
            m, text, r, ok = ride(stuck={j: at}); far, jump, ask, still = looks(m); begun = m.log[-1, 0]; must(name + ": noticed, holds still", not ok and "does not follow" in text and kept(m) and still < .05 and far < FAR, f"at {begun:.1f} s, " + (f"{begun - at:.1f} s after it jammed, " if at else "") + next((l for l in text.splitlines() if "stopped" in l), "NOT STOPPED")[:110])
        def shove(m):
            m.push[0] = 12.0 if m.c.t > m.began + 9 else 0.0
        m, text, r, ok = ride(on=[shove]); must("pushed at the base: stops, holds there", not ok and "pushed" in text and kept(m) and looks(m)[3] < .05)
        def heat(m):
            m.temp = 61 if m.c.t > m.began + 8 else 40
        m, text, r, ok = ride(on=[heat]); must("61 C: stops, motors on", not ok and "hot" in text and kept(m) and looks(m)[3] < .05)
        m, text, r, ok = ride(temp=56); must("56 C: does not start", not ok and "warm" in text and not m.sent and "OFF" not in m.calls)
        m, text, r, ok = ride(deaf=fifth + .1); last = kin.to_deg(m.goal) - kin.to_deg(m.sent[0][1]); must("motors stop answering: noticed, last goal within 3 cm", not ok and "do not answer" in text and "OFF" not in m.calls and looks(m)[0] < FAR and looks(m)[3] < .05, f"last goal {last[1:4].round(1)} deg from the start")
        m, text, r, ok = ride(wrong=(97, "elbow_flex")); far, jump, ask, still = looks(m); must("a wrong reading now and then does not matter", ok and far < FAR and jump <= B.JUMP + 1e-6 and still < .05, f"{m.reads // 97} wrong ones")
        there[0] = False; m, text, r, ok = ride(); must("no camera: the arm is not moved", not ok and not m.sent and "OFF" not in m.calls); there[0] = True
        for when in (.12, .21, .30):                         # in the middle of a stroke at 25 cm/s
            hits = []

            def ctrl_c(m, at=fifth + when):
                if not hits and m.c.t > m.began + at:
                    hits.append((m.c.t, m.q.copy(), m.v.copy())); raise KeyboardInterrupt
            m, text, r, ok = ride(on=[ctrl_c]); P = np.array(m.path); z = paddle(P[:, 1:6])[0][:, 2]; T = P[:, 0]; at = np.interp(hits[0][0], T, z) if hits else np.nan
            must(f"Ctrl-C {1000 * when:.0f} ms into a fast stroke: holds where it is", bool(hits) and not ok and "by hand" in text and kept(m) and looks(m)[3] < .05 and abs(z[-1] - at) < 1.2, f"at {np.rad2deg(hits[0][2][1]):+.0f} deg/s of the elbow; came to rest {z[-1] - at:+.1f} cm from there" if hits else "never pressed")
        once = []

        def broken(m):
            if not once and m.c.t > m.began + fifth + .2:
                once.append(1); raise ZeroDivisionError("made-up mistake in the program")
        m, text, r, ok = ride(on=[broken]); must("an error in the program: holds still, motors on", bool(once) and not ok and "ZeroDivisionError" in text and kept(m) and looks(m)[3] < .05)
        warn = real[1]; subprocess_run = subprocess.run

        def dumb(*a, **k):
            raise subprocess.CalledProcessError(1, "say")
        subprocess.run = dumb; m = Motors(Clock()); park.connect = lambda port: m; time = B.time = rig.time = m.c
        with tempfile.TemporaryDirectory() as d, contextlib.redirect_stdout(io.StringIO()):
            ok = go(d)
        subprocess.run = subprocess_run; must("no voice, no movement", not ok and not m.sent)
    finally:
        sys.argv = argv; time, warn, lifts, B.time, rig.time, B.see.Eye, B.Voice, signal.signal = real
    print("\n" + ("ALL OK" if not fails else f"{len(fails)} FAILED: {fails}")); return not fails


def main():
    a = sys.argv[1:]
    if a[:1] == ["test"]:
        sys.exit(not test())
    if a and Path(a[0]).is_dir():
        report(a[0]); return
    if a[:1] != ["go"]:
        sys.exit(__doc__)
    if FLAG not in a:
        sys.exit(f"this moves the arm: add {FLAG} once Felix has said yes, the ball is away and the table is clear")
    sys.exit(not go())


if __name__ == "__main__":
    main()
