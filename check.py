"""The whole chain without the arm: drawn pictures -> ball finder -> controller -> sticking wrist -> rolling ball, through balance.py's own loop.

    for p in measure paddle tilt keep keep2 circle finger finger2 feel1 feel2 feel3 calm1 calm2 minute1 minute2 minute3 show1 show2 show3 drops juggle again faults bus; do $PY check.py $p & done; wait      # twenty-four independent parts, side by side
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


    goals = []; send = w.send; w.send = lambda g: (goals.append(np.array(g)), send(g)); w.p["sag"] = np.array([2.0, 0.0])
    w.beep = again; ok, G, found = B.tilt_test(w, PAD, DELAY, np.zeros(2)); must("tilt test passes on a good arm", ok); must("no goal jumps between its halves", np.abs(np.diff(goals, axis=0)).max() <= B.JUMP + .01, f"biggest {np.abs(np.diff(goals, axis=0)).max():.1f} deg in one tick"); must("lean found", np.abs(found - lean).max() < .5, f"{found.round(2)}, true {lean}")
    w = B.Pretend("orange", None, flip=True, lean=lean); w.beep = again; put = put_down(w); w.beep = again
    try:
        ok = B.tilt_test(w, PAD, DELAY, np.zeros(2), quiet)[0]
    except B.Stop:
        ok = False
    must("tilt test refuses an arm that tilts the wrong way", not ok)


def keep():
    eight(range(4))


def keep2():
    eight(range(4, 8))


MINE = dict(rub=(.62, .43), stick=(1.25, 1.56), lag=(.03, .05), bus=.02, cam=.046, sag=(.76, .41), lean=(.4, 2.2), drag=.015)      # the real arm, 27 Dec 2026


def let_go(w, at=(.8, -.6), after=1.5, lingers=.4):
    """a finger holds the ball for `after` s without any cue, and the hand stays in the picture for `lingers` s more"""
    at = np.array(at, float); w.x = at.copy(); w.hand = lambda t: at; put = w.step

    def step(dt):
        if w.hand and w.t > after:
            w.hand = None; w.near = w.t + lingers
        put(dt)
    w.step = step


def mine(after, lingers, seeds=range(3)):
    """This arm's own numbers; the lean is known to 1 deg only."""
    kept, rms = [], []
    for seed in seeds:
        w = B.Pretend("orange", None, seed=seed, **MINE); r = np.random.default_rng(seed + 50); let_go(w, r.uniform(-2, 2, 2), after, lingers)
        s, k, e, *_ = B.go(w, w.pad, .046, np.array(MINE["lean"]) + r.uniform(-1, 1, 2), 12, say=quiet)[0]; kept.append(k); rms.append(e)
    must(f"held {after} s, hand in the picture {lingers} s more", all(kept), f"{sum(kept)} of {len(kept)} kept, {np.nanmean(rms):.2f} cm")


def finger():
    mine(1.0, .3); mine(6.0, .5)


def finger2():
    mine(2.0, 1.0); mine(2.0, 2.0)


def play(seeds, wrong, soft=1.0, seconds=40, lingers=.4):
    """feel.py: the ball is put on by hand, and again 2 s after every fall. wrong: deg by which the first guess of the lean is off, each way"""
    import feel as F
    share, longest, falls = [], [], 0
    for seed in seeds:
        w = B.Pretend("orange", None, seed=seed, **MINE); r = np.random.default_rng(seed + 90); put, state = w.step, dict(off=0.0, on=1e9, falls=0)

        def step(dt, w=w, r=r, put=put, state=state):
            if w.x is None and w.hand is None and w.t > state["off"] + 2:
                at = r.uniform(-2, 2, 2); w.hand = lambda t: at; state["on"] = w.t + 1
            if w.hand and w.t > state["on"]:
                w.hand = None; w.near = w.t + lingers
            had = w.x is not None; put(dt); fell = had and w.x is None; state["off"] = w.t if fell else state["off"]; state["falls"] += fell
        w.step = step; stays = F.feel(w, w.pad, np.array(MINE["lean"]) + r.choice([-wrong, wrong], 2), seconds, soft, say=quiet); share.append(sum(stays) / seconds); longest.append(max(stays, default=0)); falls += state["falls"]
    must(f"by feel, lean guessed {wrong} deg wrong, soft {soft}", min(longest) > .6 * seconds, f"longest stays {np.round(longest, 0)} of {seconds} s, {falls} falls")


def feel1():
    play((0, 1), 1.0); play((2,), 2.0)


def feel2():
    play((3,), 1.0, .7); play((4,), 1.0, 1.3)


def feel3():
    """as it was on 27 Dec 2026: the hand stays in the picture for a second, the lean is guessed 4.5 deg wrong. The first feel.py dropped every ball"""
    play((5, 6), 3.2, seconds=20, lingers=1.0)


def carried(seeds, wrong, most, seconds=17):
    """The arm that swung from -19 to +14 deg on 27 Dec 2026 (balance.SPRUNG). A hand brings the ball in from the side, holds it, lets go and lingers; 3.5 s later
    it is taken away and brought in again. Is it kept, and how far does the wrist swing, from the moment the ball comes in?"""
    import feel as F
    falls, puts, swings = 0, 0, []
    for seed in seeds:
        w = B.Pretend("orange", None, seed=seed, **B.SPRUNG); r = np.random.default_rng(seed + 40); put, st, Q = w.step, dict(next=2.5, on=1e9, gone=1e9, falls=0, puts=0), []

        def step(dt, w=w, r=r, put=put, st=st, Q=Q):
            if w.x is None and w.hand is None and w.t > st["next"]:
                at, a, t0, T = r.uniform(-1.5, 1.5, 2), r.uniform(0, 2 * np.pi), w.t, r.uniform(.2, .7); w.hand = lambda t: at + 7 * np.array([np.cos(a), np.sin(a)]) * max(0, 1 - (t - t0) / T); st["on"] = w.t + T + r.uniform(.2, .8); st["puts"] += 1; Q.append([])
            if w.hand and w.t > st["on"]:
                w.hand = None; w.near = w.t + 1; st["gone"] = w.t + 3.5
            had = w.x is not None; put(dt)
            if had and w.x is None:
                st["next"] = w.t + .8; st["falls"] += 1
            if w.x is not None and w.hand is None and w.t > st["gone"]:
                w.x = None; st["next"] = w.t + .8
            if Q:
                Q[-1].append(w.q[0])
        w.step = step; a = r.uniform(0, 2 * np.pi); F.feel(w, w.pad, np.array(B.SPRUNG["lean"]) + wrong * np.array([np.cos(a), np.sin(a)]), seconds, say=quiet); swings += [np.ptp(q) for q in Q if len(q) > 1 / B.sim.DT]; falls += st["falls"]; puts += st["puts"]
    must(f"ball carried in by hand, lean guessed {wrong} deg wrong: kept, and calm", falls <= .15 * puts and np.median(swings) < most, f"{falls} falls after {puts} times put on; swing {np.median(swings):.1f} deg, 9 in 10 under {np.percentile(swings, 90):.1f}")


def calm1():
    carried(range(4), 3.0, 8.0)


def calm2():
    carried(range(4, 8), 1.0, 6.0)


def minute(seed, wrong):
    """The pass mark: the ball put on once, a whole minute, while the paddle droops 2 deg more in the jaws (as on 27 Dec 2026, 19:25)."""
    import feel as F
    w = B.Pretend("orange", None, seed=seed, **B.SPRUNG); put, Q, st = w.step, [], dict(falls=0, hand=1e9); start = w.p["lean"].copy(); at = np.random.default_rng(seed).uniform(-1.5, 1.5, 2)

    def step(dt):
        w.p["lean"] = start + np.array([2.0, .3]) * min(1, w.t / 60)
        if w.t > 2.5 and st["hand"] == 1e9:
            w.hand = lambda t: at; st["hand"] = w.t + 1
        if w.hand and w.t > st["hand"]:
            w.hand = None; w.near = w.t + .8
        had = w.x is not None; put(dt); st["falls"] += had and w.x is None
        if w.t > 9:
            Q.append((*w.q, *(w.x if w.x is not None else (9, 9))))
    w.step = step; a = 2.4 * seed; F.feel(w, w.pad, start + wrong * np.array([np.cos(a), np.sin(a)]), 65, say=quiet); Q = np.array(Q); swing = np.ptp(Q[:, 0] + 2 * np.linspace(9, 65, len(Q)) / 60)
    must(f"one ball, a whole minute, the paddle droops 2 deg more, lean guessed {wrong} deg wrong", st["falls"] == 0 and swing < 8, f"{st['falls']} falls; from 9 s on: swing {swing:.1f} deg, ball within {np.percentile(np.linalg.norm(Q[:, 2:], axis=1), 95):.1f} cm")


def figures(names, seed, most, flick=0.0, at=8.5):
    """The ball put on once, then rolled along the figures of show.py. flick: cm/s, a push from the side, `at` s: 8.5 is before the first figure, the ball in the middle."""
    import feel as F, show
    w = B.Pretend("orange", None, seed=seed, **B.SPRUNG); put, st = w.step, dict(falls=0, hand=1e9, flick=at if flick else 1e9); start = w.p["lean"].copy(); notes = []; s = show.Show(names)

    def step(dt):
        if w.t > 2.5 and st["hand"] == 1e9:
            w.hand = lambda t: np.zeros(2); st["hand"] = w.t + 1
        if w.hand and w.t > st["hand"]:
            w.hand = None; w.near = w.t + .5
        if w.t > st["flick"] and w.x is not None:
            w.v = w.v + np.array([0, flick]); st["flick"] = 1e9
        had = w.x is not None; put(dt); st["falls"] += had and w.x is None
    w.step = step; F.feel(w, w.pad, start + np.array([.7, -.7]), min(12 + s.long * 1.15, 50), say=quiet, notes=notes, show=s); N = np.array(notes); on = (N[:, 8] == 1) & ~np.isnan(N[:, 4]); e = np.linalg.norm(N[on, 4:6] - N[on, 6:8], axis=1) if on.any() else np.array([9.0])
    must(f"rolls along: {', '.join(names)}" + (f", flicked at {flick:.0f} cm/s after {at:.0f} s" if flick else ""), st["falls"] == 0 and np.median(e) < most and on.sum() > 200, f"{st['falls']} falls; {np.median(e):.1f} cm from where it should be, 95 % under {np.percentile(e, 95):.1f}; went out to {np.linalg.norm(N[on, 4:6], axis=1).max():.1f} cm")


def drops():
    """drops.py: bounciness from made-up sound, the fall from made-up pictures"""
    import drops as D
    must("bounciness and fall of a dropped ball", D.test())


def juggle():
    """juggle.py: swings, then drops with no, one, three and any number of strokes, on its pretend arm"""
    import juggle as J
    must("bouncing, step by step", J.test())


def show1():
    figures(["circle", "eight"], 1, 1.2)


def show2():
    figures(["corners", "back"], 2, 1.2)


def show3():
    figures(["circle"], 3, 1.5, flick=15.0)       # as hard as the real one on 27 Dec 2026. With at=14, the ball out on its circle, the same flick loses it: too little paddle left to stop on


def minute1():
    minute(1, 1.0)


def minute2():
    minute(2, 1.0)


def minute3():
    minute(3, 2.0)


def again():
    """knocked off the paddle at 8 s and at 18 s, put back 2 s later: feel.py goes on by itself, and learns nothing from the hand"""
    import feel as F
    w = B.Pretend("orange", None, seed=5, **MINE); put, state = w.step, dict(off=0.0, on=1e9, knocks=[8.0, 18.0]); r = np.random.default_rng(7)

    def step(dt):
        if w.x is None and w.hand is None and w.t > state["off"] + 2:
            at = r.uniform(-2, 2, 2); w.hand = lambda t: at; state["on"] = w.t + 1
        if w.hand and w.t > state["on"]:
            w.hand = None; w.near = w.t + .4
        if state["knocks"] and w.t > state["knocks"][0] and w.x is not None and not w.hand:
            state["knocks"].pop(0); w.v = w.v + np.array([60.0, 20.0])
        had = w.x is not None; put(dt); state["off"] = w.t if had and w.x is None else state["off"]
    w.step = step; stays = F.feel(w, w.pad, np.array(MINE["lean"]) + 1.0, 32, say=quiet)
    must("knocked off twice, goes on when the ball is back", len(stays) == 3 and stays[-1] > 8, f"stays {np.round(stays, 1)} s")


def circle():
    w = B.Pretend("orange", None, seed=3); let_go(w); s, k, e, *_ = B.go(w, PAD, DELAY, np.zeros(2), 25, circle=3.0, say=quiet)[0]; must("circle of 3 cm", k, f"{e:.2f} cm off the circle")

def eight(seeds):
    kept, rms = [], []
    for seed in seeds:
        w = B.Pretend("orange", None, seed=seed); let_go(w, at=np.random.default_rng(seed).uniform(-1.8, 1.8, 2)); s, k, e, *_ = B.go(w, PAD, DELAY, np.zeros(2), 20, say=quiet)[0]; kept.append(k); rms.append(e)
    must("ball kept 20 s on four different arms", all(kept), f"{sum(kept)} of 4, {np.median(rms):.2f} cm from the middle")


def faults():
    w = B.Pretend("orange", None, flip=True); let_go(w); s, k, *_ = B.go(w, PAD, DELAY, np.zeros(2), 10, say=quiet)[0]; must("a dropped ball is noticed", not k and s < 5, f"after {s:.1f} s"); must("goals stayed within the limit", np.abs(np.array([g for _, g in w.goals])).max() <= B.MOST + .1)
    w = B.Pretend("orange", None); let_go(w); w.tilt = lambda: np.array([12.0, 0.0])
    try:
        B.go(w, PAD, DELAY, np.zeros(2), 10, say=quiet); ok = False
    except B.Stop as e:
        ok = "follow" in str(e)
    must("a blocked wrist stops the run", ok)


def bus():
    """rig.Arm and balance.Real, the code for the real arm, on made-up motors (first written by the reviewer of 26 Dec 2026). No port, no camera."""
    import os, pathlib, time, types                                                        # noqa: E401
    names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]; os.environ["FOLLOWER_PORT"] = "/dev/none"

    class Motors:
        def __init__(s):
            s.goal, s.sag, s.block, s.wrong, s.reads, s.temp, s.sent, s.calls = {}, {}, {}, None, 0, 40, [], []

        def sync_read(s, what, motors=None, *, normalize=True, num_retry=0):
            m = motors or names
            if what != "Present_Position":
                return {j: {"Torque_Enable": 1, "Goal_Position": s.goal[j], "Present_Temperature": s.temp, "P_Coefficient": 16}[what] for j in m}
            s.reads += 1; r = {j: int(max(s.goal[j] + s.sag.get(j, 0), s.block.get(j, -9999))) for j in m}
            if s.wrong and s.reads == s.wrong[0]:
                r[s.wrong[1]] = s.wrong[2]
            return r

        def sync_write(s, what, v, *, normalize=True, num_retry=0):
            s.goal.update(v); s.sent.append(dict(v))

        enable_torque = lambda s, *a, **k: s.calls.append("on")
        disable_torque = lambda s, *a, **k: s.calls.append("OFF")
        disconnect = lambda s, disable_torque=True: s.calls.append("OFF" if disable_torque else "closed")
    M = Motors(); core, park = types.ModuleType("so101_core"), types.ModuleType("so101_core.park"); core.park = park
    park.connect = lambda port: M; park.read_pose = lambda b: {j: int(v) for j, v in b.sync_read("Present_Position", normalize=False, num_retry=3).items()}
    sys.modules["so101_core"], sys.modules["so101_core.park"] = core, park
    import kin, rig                                                                        # noqa: E401

    class NoCamera:
        there = True
        def __init__(s, *a, **k): s.out = (1, time.perf_counter(), None) if NoCamera.there else None; s.img = None
        def start(s): pass
        def stop(s): pass
    see.Eye = NoCamera; home = kin.to_raw([*kin.solve(*rig.POSE, 0.0), rig.ROLL_LEVEL], kin.ARM); met = 1700
    pitch = lambda: float(kin.fk(kin.to_deg(M.sync_read("Present_Position"))[:5])[0][2])

    def paddle_held(**k):
        M.__init__(); M.goal = {**home, "gripper": met - 45}; M.block = {"gripper": met}; [setattr(M, a, b) for a, b in k.items()]
    biggest = lambda: max((abs(b[j] - a[j]) for a, b in zip(M.sent, M.sent[1:]) for j in a if j in b), default=0) / kin.K

    paddle_held(); a = rig.Arm(); a.start(); M.wrong = (M.reads + 1, "elbow_flex", 900); a.move({"wrist_flex": 0.0}); must("one wrong reading neither stops nor throws the arm", biggest() < 3, f"biggest step {biggest():.1f} deg")
    paddle_held(); a = rig.Arm(); a.start(); M.block["wrist_flex"] = home["wrist_flex"]
    try:
        a.move({"wrist_flex": -25.0}); ok = False
    except RuntimeError:
        ok = M.goal["gripper"] == met - 45
    must("a blocked move stops and keeps the squeeze", ok)
    deg = lambda **k: {j: int(v * kin.K) for j, v in k.items()}; heavy = deg(elbow_flex=6, shoulder_lift=2, wrist_flex=3)
    paddle_held(sag=heavy); w = B.Real("orange", pathlib.Path("/tmp")); hold = B.level((0, 0)); log = B.Loop(w).run(lambda k, t, tilt, pic: hold(tilt), 1.0)
    must("11 deg of sag: level, no false stop", abs(w.tilt()[0]) < .6 and np.abs(log[:, 3:5]).max() < 2, f"tilt {w.tilt().round(2)}, biggest goal {np.abs(log[:, 3:5]).max():.2f}"); w.close(); must("still level after the run, motors on", abs(pitch()) < .6 and "OFF" not in M.calls, f"{pitch():+.2f} deg")
    M.sent.clear(); w = B.Real("orange", pathlib.Path("/tmp")); must("the next command does not dip the paddle", biggest() < 1 and abs(pitch()) < .6, f"biggest step {biggest():.2f} deg")
    M.wrong = (M.reads + 1, "shoulder_lift", home["shoulder_lift"] + 200); w.tilt(); M.wrong = (M.reads + 1, "wrist_roll", home["wrist_roll"] + 300); must("one wrong reading in the loop is ignored", abs(w.tilt()[1]) < 1)
    M.sag = {**heavy, "elbow_flex": heavy["elbow_flex"] + int(8 * kin.K)}
    try:
        B.Loop(w).run(lambda k, t, tilt, pic: np.zeros(2), 1.0); ok = False
    except B.Stop as e:
        ok = "pushed" in str(e)
    must("a real push stops it", ok)
    paddle_held(); w = B.Real("orange", pathlib.Path("/tmp")); M.temp = 61
    try:
        B.Loop(w).run(lambda k, t, tilt, pic: np.zeros(2), 1.0); ok = False
    except B.Stop as e:
        ok = "hot" in str(e) and "OFF" not in M.calls
    must("heat stops it, motors stay on", ok)
    try:
        B.Real("orange", pathlib.Path("/tmp")); ok = False
    except RuntimeError as e:
        ok = "warm" in str(e)
    must("no start with warm motors", ok); paddle_held(); NoCamera.there = False; M.sent.clear()
    try:
        B.Real("orange", pathlib.Path("/tmp")); ok = False
    except B.Stop:
        ok = not M.sent
    must("no camera: the arm is not moved", ok)


for part in sys.argv[1:] or ("measure", "paddle", "tilt", "keep", "keep2", "circle", "finger", "finger2", "feel1", "feel2", "feel3", "calm1", "calm2", "minute1", "minute2", "minute3", "show1", "show2", "show3", "drops", "juggle", "again", "faults", "bus"):
    globals()[part]()
print("\n" + ("ALL OK" if not fails else f"{len(fails)} FAILED: {fails}")); sys.exit(bool(fails))
