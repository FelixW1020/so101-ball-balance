"""The swinging bounce (rhythm.py) on the full pretend arm of try_bounce.py: drawn pictures' places, the ball's estimate, the stops, all as on the arm. Nothing touches hardware.

    $PY try_rhythm.py [beat|swing|still|all] [balls] [case=now] [sd=35] [key=value for the settings ...]      # how many balls make 10 in a row
    $PY try_rhythm.py errors beat                       # the same with one thing worse than expected at a time
    $PY try_rhythm.py tune beat 600 out.json start.json
    $PY try_rhythm.py fit beat [240]                    # the film showed another hand (hand.json): settings for that hand, kept only if they are clearly better on new balls"""
import sys
from concurrent.futures import ProcessPoolExecutor

sys.dont_write_bytecode = True
import numpy as np  # noqa: E402

PLAYED = dict(servo="rhythm", trust=True, freeze=.02, quick=False, room=1.0, max_tilt=4.0, margin=.009, e0=.765, dull=.0011, grip=.37, lean_sd=.7, late=.0016, sight=__import__("juggle").SIGHT, flex=(37.0, 1.19, .25, -1.4), roll=(70.0, 1.95, .47, .4), lead=.012)      # what juggle.py gives the Bouncer, too


def row(tops, low=2.5):
    best = n = 0
    for h in tops:
        n = n + 1 if h >= low else 0; best = max(best, n)
    return best


def ball(a):
    import try_bounce as T
    seed, case, kind, sd, plan, more = a
    if isinstance(case, tuple):                             # an error case, dropped from as high as this way of beginning wants it
        T.CASES["mixed"] = T.CASES[case[0]] | dict(drop=case[1]); case = "mixed"
    r = T.one(seed, case, 9.0, drops=int(more.get("drops", 1)), start=kind, beat=(plan.get("land", 0.0), sd) if kind == "beat" else None, height=plan["hop"], plan=plan, **PLAYED | {k: v for k, v in more.items() if k != "drops"}); return row(r["tops"]), r["hits"], r["why"].split(":")[0], float(np.mean(r["tops"] or [0])), float(np.quantile(r["ticks"], .99)), r["peak"], max(r["ticks"])


def many(kind, n=220, case="now", sd=35.0, seed=1, pool=None, plan=None, **more):
    import hand
    import rhythm
    import try_bounce as T
    if case == "film":                                      # the hand as last read from a film: it is both what the pretend arm does and what the program believes
        case = ("film", T.CASES[COMES[kind]]["drop"])
    p = (rhythm.settings(kind) if plan is None else plan) | (dict(hand=hand.current()) if case[0] == "film" else {}) | {k: more.pop(k) for k in list(more) if k in rhythm.Rhythm.__init__.__kwdefaults__}; return list(pool.map(ball, [(seed + i, case, kind, sd, p, more) for i in range(n)], chunksize=4))


def show(name, R):
    h = np.array([r[0] for r in R]); why = {}
    for r in R:
        k = "too low" if r[2].startswith("hits") else "too high" if r[2].endswith("high") else r[2]; why[k] = why.get(k, 0) + 1
    print(f"{name}: 10 in a row {np.mean(h >= 10):.0%}, 20: {np.mean(h >= 20):.0%}, middle row {np.median(h):.0f}; hops {np.median([r[3] for r in R]):.1f} cm; paddle up to {np.median([r[5] for r in R]):.0f} cm/s; tick {1000 * max(r[4] for r in R):.1f} ms | " + ", ".join(f"{v / len(R):.0%} {k}" for k, v in sorted(why.items(), key=lambda q: -q[1])), flush=True)


COMES = dict(beat="now", swing="now10", still="now17")      # how high the ball is dropped each way: 8 to 11 cm in step with the ticks, 10 to 14 cm at any moment, 17 to 23 cm on a paddle that waits still
ERRORS = "nowslips nowfits nowcam nowblind nowlost nowdull nowlively nowkick nowcareful nowwild nowtick nowlever nowshort nowfirm nowloose nowstrong nowweak now48 now32".split()
RANGE = dict(A=(.4, 3), f=(2.8, 4.6), land=(-60, 60), kp=(.1, 1.2), kv=(.02, .5), ki=(0, .12), aim=(-1, 4), hop=(6, 12), wmin=(0, 16), wmax=(28, 60), wT=(110, 500), gv=(.4, 1.1), ath=(.2, 3), aw=(3, 60), ae=(.3, 6), et=(-1, 6), avq=(20, 400), vq=(-120, 160), aq=(2, 40), au=(200, 4000), aa=(700, 9000), hpred=(.4, 1.6), freeze=(.012, .04), tv=(0, .04), rest=(0, 1), dw=(.02, .1), df=(.08, .4), soft=(.1, 1))


def tune(kind, secs, out, pool, start, per=20, wide=.05, film=False):
    """tries variations of the settings on the full pretend arm, half of the balls under harder conditions than expected, and keeps to the best quarter"""
    import json
    import time
    import try_bounce as T
    base = COMES[kind]; hard = [(c + "_film" * film, z) for c, z in [(base, 35.0)] * 3 + [("nowdull", 45.0), ("nowkick", 45.0), ("nowwild", 60.0)]]; T0 = T.CASES[base]["drop"]; drop = dict(still=("A", "f", "land")).get(kind, ()); keys = [k for k in RANGE if k not in drop]; lo, hi = (np.array([RANGE[k][i] for k in keys]) for i in (0, 1)); g = np.random.default_rng(int(time.time())); m = np.clip((np.array([start[k] for k in keys]) - lo) / (hi - lo), 0, 1); sd = np.full(len(keys), wide); t0 = time.time(); turn = 0
    while time.time() - t0 < secs:
        X = np.clip(m + sd * g.standard_normal((24, len(keys))), 0, 1); X[0] = m; jobs = [(1000 * turn + i, (c, T0), kind, z, start | dict(zip(keys, (lo + x * (hi - lo)).tolist())), {}) for x in X for i, (c, z) in enumerate(hard * per)]; h = np.array([r[0] for r in pool.map(ball, jobs, chunksize=6)]).reshape(24, -1); F = (h >= 10).mean(1) + .02 * np.minimum(h, 10).mean(1); best = np.argsort(-F)[:6]; m = .7 * X[best].mean(0) + .3 * m; sd = np.maximum(.7 * X[best].std(0) + .3 * sd, .02); turn += 1; open(out, "w").write(json.dumps(start | dict(zip(keys, (lo + m * (hi - lo)).round(4).tolist())))); print(f"  round {turn}: middle {F[0]:.2f}, best {F.max():.2f}, all {F.mean():.2f}", flush=True)
    return json.loads(open(out).read())


if __name__ == "__main__":
    if sys.argv[1:2] == ["tune"]:
        import json
        with ProcessPoolExecutor(10) as pool:
            kind, secs, out = sys.argv[2], float(sys.argv[3]), sys.argv[4]; new = tune(kind, secs, out, pool, json.loads(open(sys.argv[5]).read())); show(f"{kind}, new balls", many(kind, 440, COMES[kind], seed=500001, pool=pool, plan=new))
        sys.exit()
    if sys.argv[1:2] == ["fit"]:
        import json
        import hand
        import rhythm
        kind = sys.argv[2]; now = hand.current()
        if not now:
            sys.exit("no hand.json: the hand is the one the settings were made for")
        old = rhythm.settings(kind) | dict(hand=now); (rhythm.HERE / "runs" / "tuned").mkdir(parents=True, exist_ok=True)
        with ProcessPoolExecutor(10) as pool:
            new = tune(kind, float(sys.argv[3]) if len(sys.argv) > 3 else 240.0, str(rhythm.HERE / "runs" / "tuned" / f"hand_{kind}.json"), pool, old, per=8, wide=.09, film=True); a, b = (many(kind, 400, "film", seed=500001, pool=pool, plan=p) for p in (old, new)); show("before", a); show("fitted", b)
        if np.mean([r[0] >= 10 for r in b]) > np.mean([r[0] >= 10 for r in a]) + .04:
            d = json.loads(hand.FILE.read_text()); d.setdefault("settings", {})[kind] = {k: v for k, v in new.items() if k != "hand"}; hand.FILE.write_text(json.dumps(d) + "\n"); print("clearly better: written to hand.json, used from now on")
        else:
            print("not clearly better: nothing changed")
        sys.exit()
    if sys.argv[1:2] == ["errors"]:
        with ProcessPoolExecutor(10) as pool:
            import try_bounce as T
            for case in [COMES[sys.argv[2]], *ERRORS]:
                show(f"{sys.argv[2]}, {case}", many(sys.argv[2], 220, (case, T.CASES[COMES[sys.argv[2]]]["drop"]), seed=700001, pool=pool))
        sys.exit()
    a = [x for x in sys.argv[1:] if "=" not in x]; kw = dict(x.split("=") for x in sys.argv[1:] if "=" in x); case = kw.pop("case", None); kw = {k: float(v) for k, v in kw.items()}
    with ProcessPoolExecutor(10) as pool:
        for kind in ("beat", "swing", "still") if not a or a[0] == "all" else (a[0],):
            show(f"{kind}, {case or COMES[kind]}", many(kind, int(a[1]) if len(a) > 1 else 220, case or COMES[kind], pool=pool, **kw))
