"""Drops balls on a pretend paddle and lets bounce.Bouncer play. The arm, ball and camera here are written apart from the class. Nothing touches hardware.
    $PY try_bounce.py CASE [height] [runs] [seconds] [first seed] [key=value for Bouncer ...]      CASE: normal, worse, whole, off3, worsewhole or a name in ONE"""
import json
from pathlib import Path
import math
import sys
import time

sys.dont_write_bytecode = True
P = __file__.rsplit("/", 1)[0] if "/" in __file__ else "."; sys.path.insert(1, P)
import numpy as np  # noqa: E402
import see  # noqa: E402
import bounce as BB  # noqa: E402
from bounce import Bouncer, D, G  # noqa: E402
import wrist_model as WM  # noqa: E402

d = json.load(open(P + "/shape.json")); SH = see.Shape(*(d[k] for k in "fabe")); POSE = d["pose"]
NORMAL = dict(e=(.75, .85), e_sc=.02, lean_off=1.0, lean_sd=1.0, slow=1.0, model=.1, rub=1.0, cam=0.0, camj=.003, size=.015, bias=.01, px=.4, lens=1.0, lost=.03, give=1.0, grip=(.4, .7), kick=.3, dome=.1, creep=.5, off=1.5, drop=(5, 10), push=4.0, need=0.0, dead=.008)
WORSE = NORMAL | dict(e=(.70, .90), e_sc=.03, lean_off=2.0, slow=.7, rub=1.4, cam=.015, size=.03, lens=1.1, lost=.10, give=3.0, dome=.17, off=2.0)
LATE = dict(joints=((37.0, 1.19, .25, -1.4, 1.3, 215.0), (70.0, 1.95, .47, .4, 1.3, 215.0)), dead=.045)      # measured with quick tilts, 27 Dec 2026 (juggle.py flick); forward/back lies between 30 and 55 ms
SERVO = dict(acc=2232.0, joints=((23.0, .48, .8, -1.1, 1.3, 215.0), (52.0, 1.7, .3, .55, 1.3, 120.0)), dead=.015)      # the motor plans its own way to each goal, never quicker than its setting (254 = 2232 deg/s2): fits the logs of 27 Dec 2026
REAL = dict(wrist=True, dead=0.0)       # the wrist as fitted to all rounds of 27 Dec 2026 and checked on four others (wrist_model.py)
SOFT = NORMAL | dict(e=(.65, .72))        # measured 27 Dec 2026 with the paddle not braced: .67
CASES = dict(soft=SOFT, soft2=SOFT | dict(give=2.7), braced=SOFT | dict(give=1.7), late=SOFT | dict(give=1.7) | LATE, real=SOFT | dict(give=1.7, drop=(8, 10), e=(.68, .74), dull=.002) | REAL, realhigh=SOFT | dict(give=1.7, drop=(13, 15), e=(.68, .74), dull=.002) | REAL, realtop=SOFT | dict(give=1.7, drop=(18, 20), e=(.68, .74), dull=.002) | REAL, realfree=SOFT | dict(give=1.7, drop=(8, 10)) | REAL | dict(cap=1e5), near=SOFT | dict(give=1.7, drop=(8, 10), at=(-2.5, .5)) | REAL, servo=SOFT | dict(give=1.7) | SERVO, servofree=SOFT | dict(give=1.7) | SERVO | dict(acc=1e6), softworse=WORSE | dict(e=(.62, .75)), normal=NORMAL, worse=WORSE, whole=NORMAL | dict(need=1.0), off3=NORMAL | dict(off=-3.0), worsewhole=WORSE | dict(need=1.0))
CASES.update(now=SOFT | dict(give=.5, drop=(8, 11), e=(.64, .71), e_sc=.03, dull=(0, .001), hand=True, stiff=2.0, tick=13, wrist=True, dead=0.0, side=6.0, place=((-1.8, 1.5), (-1.0, 1.7)), size=.04, px=.9, pads=(.2, .7), lean_off=1.5))      # the arm as measured on 28 Dec 2026: the hand hangs on a one-sided play, wrist motor at 64, 13 ms a tick (the arm: 10), bounciness from sound and film; dropped as Felix dropped 34 balls: 6 cm/s sideways, 2 cm too near the arm on average; pictures as noisy as his rounds showed when they were played through the program again, the paddle's place .2 cm and .7 deg off
CASES.update(nowslips=CASES["now"] | dict(hand="slips"), nowfits=CASES["now"] | dict(hand="fits"), nowcam=CASES["now"] | dict(cam=.01), nowblind=CASES["now"] | dict(need=1.0), nowlost=CASES["now"] | dict(lost=.1), nowhigh=CASES["now"] | dict(drop=(13, 16)))
CASES.update(nowdull=CASES["now"] | dict(e=(.59, .64)), nowlively=CASES["now"] | dict(e=(.71, .77)), now32=CASES["now"] | dict(stiff=1.0), now48=CASES["now"] | dict(stiff=1.5), nowtick=CASES["now"] | dict(tick=18), nowkick=CASES["now"] | dict(kick=.8, e_sc=.05), nowlean=CASES["now"] | dict(lean_err=1.5) if "lean_err" in CASES["now"] else CASES["now"], nowcareful=CASES["now"] | dict(side=3.0, place=((0.0, 1.2), (0.0, 1.2))), nowwild=CASES["now"] | dict(side=11.0, place=((-1.8, 2.2), (-1.0, 2.2))), nowlever=CASES["now"] | dict(lever=.15), nowshort=CASES["now"] | dict(lever=-.15))
CASES.update({n: CASES["now"] | dict(times=t) for n, t in dict(nowfirm=dict(kn=1.35, kp=1.35), nowloose=dict(kn=.7, kp=.7), nowstrong=dict(F=1.5, k2=1.5), nowweak=dict(F=.7, k2=.7), nowtight=dict(kn=2.0, kp=2.0, F=2.0, k2=2.0), nowcalm=dict(c=3.0)).items()})      # another hand than believed, as after a turn of the screws
CASES.update(film=CASES["now"] | dict(hand="film"))
CASES.update({f"now{a}": CASES["now"] | dict(drop=(a, b)) for a, b in ((10, 14), (15, 20), (17, 23))})
CASES.update(high=NORMAL | dict(drop=(8, 10)), worsehigh=WORSE | dict(drop=(8, 10)))
CASES.update({f"{n}_film": CASES[n] | dict(hand="film") for n in ("now", "now10", "now17", "nowdull", "nowkick", "nowwild")})
# the round of 28 Dec 2026, 12:03 (26 bounces) put through the program again: every picture was twice as far from what was expected as in `film`
FOUND = json.loads((Path(__file__).parent / "finder.json").read_text()) if (Path(__file__).parent / "finder.json").exists() else [[0, None, None, None]]; SPEEDS = np.array([f[0] for f in FOUND]); ROWS = .057e-3
CASES.update(seen=CASES["film"] | dict(streak=True, cam=.009, size=.06, px=2.5, kick=1.3, e=(.70, .82), e_sc=.05))      # with the camera's real flaws: what the program did not know on 28 Dec 2026
CASES.update(sharp=CASES["seen"] | dict(streak=False, px=1.0, size=.03))      # with the shutter open for 5 ms instead of 14: no streaks
CASES.update(weak=CASES["sharp"] | dict(works=(.35, .60), grip=(.15, .40)))      # as the room camera saw it on 28 Dec 2026 (17:43 and 15:14): a tilt sends the ball only about half as far sideways as reckoned, and the ball keeps three quarters of its sideways speed
CASES.update(real=CASES["film"] | dict(size=.08, px=2.8, kick=2 * CASES["film"].get("kick", .4), e=(.70, .80), e_sc=.06))
ONE = dict(e=dict(e=(.70, .90), e_sc=.03), lean=dict(lean_off=2.0), slow=dict(slow=.7), rub=dict(rub=1.4), cam=dict(cam=.015), camearly=dict(cam=-.015), size=dict(size=.03), lens=dict(lens=1.1), lost=dict(lost=.1), give=dict(give=3.0), give6=dict(give=6.0), dome=dict(dome=.17))
CASES.update({"1" + k: NORMAL | v for k, v in ONE.items()}); CASES.update({"no_" + k: WORSE | {a: NORMAL[a] for a in v} for k, v in ONE.items() if k not in ("camearly", "give6")})


def view(lens):
    """The camera has another lens than believed: what the outline fit makes of it -> true and believed paddle"""
    if lens == 1:
        p = SH.paddle(POSE); return p, p
    true = see.Shape(SH.f * lens, SH.a, SH.b, SH.e); x, _ = SH.fit(true.drawn(POSE), POSE); return true.paddle(POSE), SH.paddle(x)


def drawn_hand(q, g, kind, times={}):
    """one of the hands that fit the film: with or without a part that slips, every number drawn anew"""
    slips = kind == "slips" or kind is True and g.random() < .4
    if kind == "film":                                     # as hand.py read it from the last round without a ball
        import hand; return WM.OneSided(q, **{n: v * math.exp(.06 * float(g.normal())) for n, v in (WM.OneSided.FOUND | hand.current()).items() if n in hand.KEYS})
    k = dict(WM.OneSided.SLIPS if slips else WM.OneSided.FOUND); sd = dict(kn=.05, kp=.12, F=.08, k2=.1, c=.12, x=.1, sl=.2) if slips else dict(kn=.05, kp=.1, F=.15, k2=.3, c=.2)
    if kind != "fits":
        k |= {n: k[n] * math.exp(s * float(g.normal())) for n, s in sd.items()} | dict(share=.98 + .03 * float(g.normal()))
    return WM.OneSided(q, **{n: v * times.get(n, 1.0) for n, v in k.items()})


def one(seed, case, secs=15.0, trace=None, drops=1, beat=None, **kw):
    """beat: (deg after the paddle's wanted hit, how much that scatters): when the ball lands, if whoever drops it keeps to the beat; None: at any moment. drops: the same arm and Bouncer play that many balls; only the last one counts (the earlier ones are taken away after 4 s)"""
    early = []
    c = CASES[case]; g = np.random.default_rng(seed); U = lambda a, b: float(g.uniform(a, b)); true, pad = view(c["lens"]); pad = SH.paddle(np.array(POSE) + [g.normal(0, c["pads"][1]), g.normal(0, c["pads"][1]), g.normal(0, c["pads"][0]), 0, 0, 0]) if "pads" in c else pad; n = np.cross(true.fwd, true.left); n = -n if n[1] > 0 else n; O, FW, LF, UP = (np.array(v, float) for v in (true.o, true.fwd, true.left, n))
    lean = np.array([U(7, 12), U(3.5, 6.5)]); a = U(0, 2 * np.pi); off = c["lean_off"] * (1.0 if case.startswith("worse") or case == "1lean" else U(0, 1)); guess = lean + off * np.array([math.cos(a), math.sin(a)]); joint = []
    for w, z, rub, sag, brk, top in c.get("joints", ((21.0, .62, .62, -1.1, 1.34, 215.0), (28.0, .85, .51, .8, 1.2, 120.0))):
        joint.append([w * c["slow"] * U(1 - c["model"], 1 + c["model"]), z * U(.8, 1.2), rub * c["rub"] * U(.8, 1.2), sag + U(-.3, .3), brk, top])
    e0, grip, give = U(*c["e"]), U(*c["grip"]), U(.5, 1) * c["give"]; wn = math.sqrt(9.81 / (.10 * max(give, .15) * D)); late = .046 + c["cam"] + U(-1, 1) * c["camj"]; bias = 1 + float(g.normal(0, c["bias"])); creep = U(0, 1) * c["creep"] / 60; works = U(*c["works"]) if "works" in c else 1.0
    q = [-guess[0] + U(-1, 1), -guess[1] + U(-1, 1)]; v = [0.0, 0.0]; goals = [(0.0, *q)]; u = list(q); way, wayv = list(q), [0.0, 0.0]; J = WM.Wrist(*q, home=[U(*h) for h in WM.HOMES], cap=c.get("cap", WM.CAP)).joints if c.get("wrist") else None; H = WM.Hand(q[0], (WM.SWAY[0] * U(.93, 1.07), U(.06, .15), c["sway"] + U(-.1, .1))) if c.get("sway") else drawn_hand(q[0], g, c["hand"], c.get("times", {})) if c.get("hand") else None; sens = list(q); dyn = dynv = 0.0; b = Bouncer(pad, guess, **kw)
    r, a = (abs(c["off"]) if c["off"] < 0 else c["off"] * math.sqrt(U(0, 1))), U(0, 2 * np.pi); X = np.array([r * math.cos(a), r * math.sin(a), U(*c["drop"])]); V = np.zeros(3); s = np.zeros(2); hand = U(1.0, 1.4); free = False; f0 = -lean[0]
    dull = U(*c["dull"]) if isinstance(c.get("dull"), tuple) else c.get("dull", .0002); every = c.get("tick", 10)
    if J and c.get("stiff"):
        J[0].lag *= U(.9, 1.1) / c["stiff"]; J[0].rub *= U(.8, 1.2) / c["stiff"]; J[1].lag *= U(.9, 1.1); J[1].rub *= U(.8, 1.2)
    if kw.get("start", "still") != "still":
        f = kw["plan"]["f"]; hand += 2.2; fall = math.sqrt(2 * X[2] / G)
        if beat:
            off_ = (beat[0] + beat[1] * float(g.normal())) / 360; hand = (round((hand + fall) * f) + off_) / f - fall
    if J and c.get("lag"):                                     # the wrist follows more slowly than the program believes
        J[0].lag *= c["lag"]
    dt = .001; t = 0.0; past3 = []; lasthit = 0.0; nextpic = U(0, 1 / 30); pics = []; hits = 0; why = "still going"; told = 0.0; ticks = []; wo = vo = 0.0; tops = []; near = []; hitw = []; peak = 0.0; t0 = hand; nt = 0; wrong = []; hurry = 0.0; lastu = list(q)
    lev_ = 22 * c.get("lever", 0.0) * D      # the sway lifts the paddle more (or less) than the same turn of the wrist would: -.08 to 0 measured in the phone's film
    zp = lambda x, y: -22.035 * (q[0] - f0) * D - lev_ * (q[0] - sens[0]) - 8 * dyn * D - x * (q[0] + lean[0] + c["dome"] * x + creep * t + dyn) * D - y * (q[1] + lean[1] + c["dome"] * y) * D
    i = -1; begun = hand; over = None
    if "place" in c:                                       # let go like a person: where it meets the paddle, and how quick sideways
        V[:2] = g.normal(0, c["side"], 2); X[:2] = [g.normal(*p) for p in c["place"]] - V[:2] * math.sqrt(2 * X[2] / G)
    if "at" in c:
        X[:2] = np.array(c["at"]) + g.normal(0, .5, 2)
    def fresh():
        r, a = (abs(c["off"]) if c["off"] < 0 else c["off"] * math.sqrt(U(0, 1))), U(0, 2 * np.pi); x = np.array([r * math.cos(a), r * math.sin(a), U(*c["drop"])]); w = np.zeros(3)
        if "place" in c:
            w[:2] = g.normal(0, c["side"], 2); x[:2] = [g.normal(*p) for p in c["place"]] - w[:2] * math.sqrt(2 * x[2] / G)
        return x, w
    while True:
        i += 1; t = i * dt
        if over is None and t > hand + (secs if drops == 1 else 4.0):
            over = "still going"
        if over:
            why = over; over = None
            if drops == 1:
                break
            drops -= 1; early.append(hits); X, V, s, hand = *fresh(), np.zeros(2), t + 3.0 + U(1.0, 1.4)
            if "plan" in kw and beat:
                hand = (round((hand + fall) * f) + (beat[0] + beat[1] * float(g.normal())) / 360) / f - fall
            begun = hand; hits, why, tops, near, hitw, wrong, peak, pics = 0, "still going", [], [], [], [], 0.0, []; b.again()
        while len(goals) > 1 and goals[1][0] <= t - c["dead"]:
            goals.pop(0)
        u = goals[0][1:] if goals[0][0] <= t - c["dead"] else u
        for k in (0, 1):
            if J:
                q[k] = sens[k] = J[k].step(u[k]); v[k] = J[k].speed
                if H and k == 0:
                    q[0] = H.step(q[0], v[0], dt); v[0] = H.speed
                continue
            w, z, rub, sag, brk, top = joint[k]; to = u[k]
            if "acc" in c:
                d = to - way[k]; m = c["acc"] * dt; wayv[k] += min(max(math.copysign(math.sqrt(2 * c["acc"] * abs(d)), d) - wayv[k], -m), m); wayv[k] = d / dt if abs(wayv[k] * dt) > abs(d) and abs(d) < .02 or c["acc"] > 1e5 else wayv[k]; way[k] += wayv[k] * dt; to = way[k]
            pull = to - q[k] + sag
            if v[k] == 0 and abs(pull) <= rub * brk:
                continue
            nv = v[k] + dt * (w * w * (pull - rub * math.copysign(1, v[k] or pull)) - 2 * z * w * v[k]); nv = 0.0 if nv * v[k] < 0 and abs(pull) <= rub * brk else min(max(nv, -top), top); v[k] = nv; q[k] += nv * dt
        w0 = -22.035 * v[0] * D - (lev_ * (v[0] - J[0].speed) if lev_ else 0.0); acc = (w0 - wo) / dt; wo = w0; dynv += dt * (wn * wn * (min(max(acc, -4000), 4000) / G * give - dyn) - .3 * wn * dynv); dyn += dt * dynv; peak = max(peak, abs(w0)) if t > 1 else 0.0
        if t < hand:
            X[2] += U(-1, 1) * .003; Xz = X
        else:
            X += V * dt; V[2] -= G * dt; h = zp(X[0], X[1])
            if X[2] < h:
                lasthit = t; hits += 1; w = w0 - 8 * D * dynv - X[0] * D * (v[0] + dynv) - X[1] * D * v[1]; vr = w - V[2]; e = min(max(e0 - dull * (vr - 100) + float(g.normal(0, c["e_sc"])), .3), .95)
                th = np.array([q[0] + lean[0] + 2 * c["dome"] * X[0] * 0 + c["dome"] * X[0] + creep * t + dyn, q[1] + lean[1] + c["dome"] * X[1]]) * D * works + g.normal(0, c["kick"], 2) * D; vt = V[:2] + vr * th; V[:2], s = (1 - grip) * vt + grip * s + e * vr * th, s + 1.5 * grip * (vt - s); V[2] = w + e * vr; X[2] = h + 1e-3; V[0] += c.get("shove", 0.0)
                tops.append(V[2] ** 2 / 2 / G); near.append((t, X[0], X[1])); hitw.append((w0, *(th / D)))
                if b.next and trace is None and hits > 2:
                    wrong.append((b.ends - t if b.plan else 0))
                if ((X[0] - c.get("rim", 0.0)) / (7.0 if "rim" not in c else 7.6)) ** 2 + (X[1] / 7.2) ** 2 > 1 or X[0] < c.get("wood", -99.0):
                    hits -= 1; over = "off the " + ("far edge" if X[0] > abs(X[1]) else "near edge" if -X[0] > abs(X[1]) else "side"); continue
                if V[2] - w < 12:
                    over = "came to rest"; continue
            if X[2] < -6:
                over = "missed the paddle"; continue
        if t >= nextpic:
            nextpic += 1 / 30; Ph, R = (q[0] + lean[0]) * D, (q[1] + lean[1]) * D; z0 = X[2] + 22.035 * (q[0] - f0) * D + lev_ * (q[0] - sens[0]); hh = z0 + X[0] * Ph + X[1] * R; C = O + FW * (X[0] - z0 * Ph) + LF * (X[1] - z0 * R) + UP * hh
            uu, vv, rr = 320 + true.f * C[0] / C[2], 180 + true.f * C[1] / C[2], true.f * 2 / C[2]; ok = g.random() > c["lost"] and vv > rr * c["need"] and rr < 60; blur = abs(V[2]) * .004 * true.f / 15
            if c.get("streak"):                                          # as the wrist camera really sees it: rows read one after the other, a falling ball drawn as a streak, the finder's circle not in its middle (finder.json: its errors in the two ball rounds of 28 Dec 2026, by the ball's speed)
                up = V[2] - w0; vv += -up * true.f / C[2] * ROWS * (vv - 90); i0 = int(np.searchsorted(SPEEDS, up)); _, miss, wide_, high = FOUND[min(max(i0 + int(g.integers(-12, 13)), 0), len(FOUND) - 1)]; size = 1 + g.normal(0, c["size"]); mid = vv + g.normal(0, c["px"]); half = rr * bias * size * .885; r_ = half / (wide_ or .93 + g.normal(0, .04)); uu += g.normal(0, .8)
                if miss is None:
                    miss = (FOUND[int(g.integers(0, len(FOUND)))][1] or 0.0) if up < -50 else 0.0; more = ()
                else:
                    a_ = 2 * half; more = (mid - high * a_ / 2, mid + high * a_ / 2, a_)
                pics.append((t + late, (uu, mid + miss, r_, *more) if ok else None))
            else:
                k = 1.0
                if c.get("cut") and vv < rr:                             # cut off by the upper edge: found less often and less exact (measured on 392 balls of the films of 28 Dec 2026)
                    part = (vv + rr) / (2 * rr); ok = ok and g.random() < np.interp(part, (.35, .4, .5, .6, .75, .9), (.4, .5, .63, .76, .91, .97)); k = float(np.interp(part, (.3, .4, .5, .6, .75, .9), (6.9, 4.6, 3.0, 1.8, 1.3, 1.0))) * (4 if g.random() < .08 else 1)
                pics.append((t + late, None if not ok else (uu + g.normal(0, c["px"] * k ** .5), vv + g.normal(0, c["px"] * k + .1 * blur), rr * bias * (1 + g.normal(0, c["size"] * k)))))
        if i % every == 0:
            pic = None
            while pics and pics[0][0] <= t:
                p = pics.pop(0); pic = p[1] and (p[0], *map(float, p[1]))
            if c.get("watch") is not None:                              # how far off is the estimate at the time it is for
                past3.append((t, *X, *V, hits, lasthit))
                if b.ball is not None and b.ball[6] > past3[0][0] and b.phase in ("join", "bounce"):
                    k_ = min(range(max(len(past3) - 14, 0), len(past3)), key=lambda j: abs(past3[j][0] - b.ball[6])); p_ = past3[k_]; d_ = b.ball[6] - p_[0]; B_ = b.ball
                    if p_[7] == b.done and abs(d_) < .02:
                        c["watch"].append((b.ball[6] - p_[8], p_[7], B_[0][0] - p_[1] - p_[4] * d_, B_[0][1] - p_[4], B_[1][0] - p_[2] - p_[5] * d_, B_[1][1] - p_[5], B_[2][0] - p_[3] - p_[6] * d_ + G * d_ * d_ / 2, B_[2][1] - p_[6] + G * d_, B_[2][2] - e0))
            enc = [round(k / .0879) * .0879 for k in (sens if H else q)]; c0 = time.perf_counter(); go = b.tick(t, enc, pic); ticks.append(time.perf_counter() - c0); go = [round(k / .0879) * .0879 for k in go]; goals.append((t, go[0] + c.get("sag", 0.0), go[1]))
            assert i == 0 or all(abs(x - y) <= BB.STEP + .1 for x, y in zip(go, lastu)); lastu = go
            if trace is not None:
                trace.append((t, X[0], X[1], X[2], zp(X[0], X[1]), q[0], b.ref[0][0], go[0], b.now[0][0] if b.now else np.nan, b.now[1][0] if b.now else np.nan, b.now[2][0] if b.now else np.nan, q[1], b.ref[1][0], b.lean[0] - lean[0], b.lean[1] - lean[1], b.e - e0, hits, b.hits))
            if b.over:
                over = b.why
            if b.phase == "wait" and t > hand + 1.2:
                over = "the drop was not noticed"
    return dict(hits=hits, why=why, tops=tops, near=near, w=hitw, ticks=ticks, peak=peak, lean=np.array(b.lean) - lean, e=b.e - e0, t=t - hand, counted=b.hits, left=(X.copy(), V.copy()), early=early, timing=wrong, b=b)


def show(case, R, name=""):
    n = np.array([r["hits"] for r in R]); go = np.array([r["why"] == "still going" for r in R]); T = np.concatenate([r["tops"][3:] or [np.nan] for r in R]); xy = np.concatenate([np.array(r["near"])[1:, 1:] if len(r["near"]) > 1 else np.zeros((0, 2)) for r in R]); tk = np.concatenate([r["ticks"] for r in R]); why = {}
    for r in R:
        k = r["why"].split(":")[0]; k = "too high" if k.endswith("cm high") and not k.startswith("hits") else "too low" if k.startswith("hits") else k; why[k] = why.get(k, 0) + 1
    tm = np.concatenate([r["timing"] or [0] for r in R])
    print(f"{case} {name}: bounces median {np.median(n):.0f}, 10 % {np.quantile(n, .1):.0f}, worst {n.min()}; still going {go.mean():.0%}; height {np.nanmean(T):.1f}+-{np.nanstd(T):.1f}; off middle {np.sqrt((xy ** 2).mean(0)).round(1)}; stroke {1000 * np.mean(tm):+.0f}+-{1000 * np.std(tm):.0f} ms; lean off {np.abs([r['lean'] for r in R]).mean(0).round(1)}; paddle up to {max(r['peak'] for r in R):.0f} cm/s; tick {1000 * np.median(tk):.2f} ms, worst {1000 * tk.max():.1f} | " + ", ".join(f"{v} {k}" for k, v in sorted(why.items(), key=lambda q: -q[1])), flush=True)


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if "=" not in x]; kw = {k: eval(v) for k, v in (x.split("=") for x in sys.argv[1:] if "=" in x)}; case = a[0]; h, n, secs, s0 = (float(a[i]) if len(a) > i else z for i, z in ((1, 6.0), (2, 40), (3, 15.0), (4, 0)))
    show(case, [one(int(s0) + i, case, secs, height=h, **kw) for i in range(int(n))], f"{h:g} cm {kw or ''}")
