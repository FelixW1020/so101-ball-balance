"""First step towards bouncing: the paddle is held level and still, you drop the ball on it, and this measures

 - how bouncy ball and paddle are together: every flight lasts e times as long as the one before (from the sound, to about a millisecond)
 - whether the wrist camera can follow a flying ball: in how many pictures it is found, and whether it "falls" at 981 cm/s2 as it must. If it seems to
   fall faster or slower, the lens number or the ball's size in the picture is off by that much

    source ~/so101/config.sh
    $PY drops.py --i-may-move-the-arm [--seconds 40]       # unfolds the arm, levels the paddle, records the film and the tripod camera's microphone
    $PY drops.py runs/<folder> [--sound FILE]              # works the numbers out again; FILE: a phone's film or sound of the same drops, if that heard them better
    $PY drops.py test                                      # on made-up sound and pictures
"""
from __future__ import annotations

import json
import signal
import subprocess
import sys
import time
import wave
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
import see  # noqa: E402

G, MIC, CAM = 981.0, "ORBBEC Audio Device", .046                      # the microphones in the depth camera on the tripod, half a metre from the paddle (the wrist camera has none; a fixed delay does no harm, only gaps count); s from a picture being taken to its arrival


def knocks(x, rate, up=2.6):
    """sound -> times of short, hard knocks (s) and how loud each is, in times the room's noise. A bounce rings on for .2 s and the next ones are ten
    times quieter: so each knock only has to stand out from the 12 ms before it"""
    from scipy.signal import butter, sosfilt
    y = np.abs(sosfilt(butter(4, (2000, min(9000, rate * .45)), "band", fs=rate, output="sos"), x.astype(float))); w = max(1, int(rate * .0015)); e = np.convolve(y, np.ones(w) / w)[:len(y)]
    step = max(1, int(rate * .0005)); e = e[: len(e) // step * step].reshape(-1, step).max(1); dt = step / rate; m = int(.012 / dt); calm = np.median(e) + 1e-9; out = []
    for i in np.flatnonzero(e > 2.2 * calm):
        if i > m + 2 and i < len(e) - 10 and e[i] > up * np.median(e[i - m:i - 2]):
            top = i + int(e[i:i + 8].argmax())
            if not out or top * dt - out[-1][0] > .03:
                out.append((top * dt, float(e[top] / calm)))
    return np.array(out).reshape(-1, 2)


def series(t, least=2, lo=.5, hi=.97):
    """Knock times -> the runs of bounces in them: each gap is `e` times the one before, the first between .12 and .6 s. -> [(first knock, gaps)]"""
    t = np.asarray(t); out = []; used = -1.0
    for i in range(len(t)):
        if t[i] <= used:
            continue
        best = []
        for j in range(i + 1, len(t)):
            g = t[j] - t[i]
            if not .12 < g < .6:
                continue
            run, last, gap = [g], t[j], g
            while True:
                k = np.flatnonzero((t > last + lo * gap) & (t < last + hi * gap))
                if not len(k):
                    break
                want = gap * (run[-1] / run[-2] if len(run) > 1 else .8); m = k[np.abs(t[k] - last - want).argmin()]; new = t[m] - last
                if len(run) > 1 and abs(new / gap - run[-1] / run[-2]) > .09:
                    break
                gap = new; run.append(gap); last = t[m]
                if gap < .05:
                    break
            if len(run) > len(best):
                best = run
        if len(best) >= least:
            out.append((t[i], np.array(best))); used = t[i] + sum(best)
    return out


def bounciness(runs):
    """-> e for every hit: a flight's length over the one's before"""
    return np.concatenate([g[1:] / g[:-1] for _, g in runs]) if runs else np.zeros(0)


def flights(pics, hits, least=4):
    """pics (n, 4): time the picture was taken, and cm over the paddle, forward, left. hits: times. For every flight between two hits: how fast does the
    ball seem to fall? -> rows: start, length, pull (cm/s2, should be 981), top (cm), how badly the curve fits (cm), pictures used, pictures there could be"""
    out = []
    for a, b in zip(hits[:-1], hits[1:]):
        if not .1 < b - a < .6:
            continue
        m = (pics[:, 0] > a + .012) & (pics[:, 0] < b - .012); t, z = pics[m, 0] - (a + b) / 2, pics[m, 1]
        if m.sum() < least:
            out.append((a, b - a, np.nan, np.nan, np.nan, m.sum(), (b - a) * 30)); continue
        p = np.polyfit(t, z, 2); out.append((a, b - a, -2 * p[0], np.polyval(p, 0), np.std(z - np.polyval(p, t)), m.sum(), (b - a) * 30))
    return np.array(out).reshape(-1, 7)


def report(folder, say=print, phone=False):
    folder = Path(folder); d = json.loads((folder / "drops.json").read_text()); w = wave.open(str(folder / "sound.wav")); rate = w.getframerate(); x = np.frombuffer(w.readframes(w.getnframes()), np.int16).reshape(-1, w.getnchannels())[:, 0]
    k = knocks(x, rate); runs = series(k[:, 0]); e = bounciness(runs); say(f"{len(k)} knocks, {len(runs)} drops with two flights or more")
    for t0, g in runs:
        say(f"  at {t0:5.1f} s: flights {', '.join(f'{1000 * v:.0f}' for v in g[:7])} ms -> tops {', '.join(f'{G * v * v / 8:.1f}' for v in g[:7])} cm; bounciness {', '.join(f'{v:.2f}' for v in (g[1:] / g[:-1])[:6])}")
    if len(e):
        say(f"bounciness {np.median(e):.3f}, from {np.percentile(e, 10):.2f} to {np.percentile(e, 90):.2f} ({len(e)} hits)")
    P = np.array(d["pics"], float).reshape(-1, 4); best = None; span = (-1.5, 1.5) if not phone else (-40, 40)          # a phone was started at any time
    if len(P) and runs:                                                   # film and sound do not share a clock: slide one over the other until the ball is lowest at the hits
        H = np.concatenate([t0 + np.concatenate([[0], np.cumsum(g)]) for t0, g in runs])
        for lag in np.arange(*span, .004):
            F = np.vstack([flights(P + np.array([lag, 0, 0, 0]), t0 + np.concatenate([[0], np.cumsum(g[:4])])) for t0, g in runs]); ok = np.isfinite(F[:, 4])
            if ok.sum() >= 2 and np.median(F[ok, 2]) > 300:                # a ball that lies still fits any flight: it has to fall
                q = np.median(F[ok, 4]) + 2 * (ok.mean() < .5)
                best = (q, lag, F) if best is None or q < best[0] else best
    if best:
        F = best[2]; ok = np.isfinite(F[:, 2]); pull = np.median(F[ok, 2]); say(f"in flight: found in {F[:, 5].sum() / F[:, 6].sum():.0%} of the pictures; seems to fall at {pull:.0f} cm/s2 (981 is right: lengths are {pull / G:.2f} times what they should be), {best[0]:.2f} cm rough; clocks {best[1]:+.2f} s")
        return dict(e=e, pull=pull, found=F[:, 5].sum() / F[:, 6].sum(), rough=best[0], flights=F)
    say("the camera did not see enough of the flights"); return dict(e=e)


def place(pad, uvr):
    """u, v, radius -> cm over the paddle, forward, left"""
    P = np.array([uvr[0] - see.W / 2, uvr[1] - see.H / 2, pad.f]) * see.BALL / uvr[2] - pad.o; return np.array([P @ np.cross(pad.fwd, pad.left), P @ pad.fwd, P @ pad.left])


def main(a):
    import balance as B
    import feel as F
    import sim
    from control import Balancer
    seconds = min(float(a[a.index("--seconds") + 1]) if "--seconds" in a else 40.0, 120.0)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, signal.default_int_handler)
    folder = B.HERE / "runs" / f"{time.strftime('%m%d_%H%M%S')}_drops"; folder.mkdir(parents=True); world = L = mic = None; pics = []
    try:                                                                  # before the arm moves: macOS may refuse the microphone, or give silence
        r = subprocess.run(["ffmpeg", "-v", "error", "-y", "-f", "avfoundation", "-i", f":{MIC}", "-t", "1", "-ac", "1", str(folder / "try.wav")], stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=15); w = wave.open(str(folder / "try.wav")) if r.returncode == 0 else None
        heard = np.frombuffer(w.readframes(w.getnframes()), np.int16) if w else np.zeros(0)
    except (subprocess.TimeoutExpired, OSError, EOFError, wave.Error) as e:
        r, heard = None, np.zeros(0); print(type(e).__name__)
    if len(heard) < 8000 or heard.std() < 1:
        sys.exit(f"no sound from {MIC!r}: allow the microphone for this terminal in System Settings, Privacy. The arm has not moved. {r.stderr[:200] if r else ''}")
    try:
        world = B.Real("orange", folder); world.give = 10.0; world.eye.red = True; pad, lean = F.glance(world); world.eye.red = False; world.eye.air = see.above(pad); world.eye.box = (60, 0, 600, 230); L = B.Loop(world, F.STEEP)
        b = Balancer(replace(sim.load(), **F.CALM, max_lean=99.0, max_tilt=F.STEEP), lean=np.array(lean)); t0 = world.now()
        mic = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "avfoundation", "-i", f":{MIC}", "-t", str(seconds + 6), "-ac", "1", str(folder / "sound.wav")], stdin=subprocess.DEVNULL, stderr=(folder / "sound.txt").open("w")); told = False

        def decide(k, t, tilt, pic):
            nonlocal told
            b.g["max_rate"] = np.full((1, 1), 15.0)
            if t > 4 and not told:
                told = True; world.speak("Paddle is level. Drop the ball on the middle, from ten centimetres. Five times.")
            if pic and pic[2]:
                pics.append((pic[1] - t0 - CAM, *place(pad, pic[2])))
            while b.k < k - 1:
                b.k += 1; b.past[:, b.k % b.past.shape[1]] = tilt
            return b.tick(tilt[None], None, [False])[0]
        L.run(decide, seconds + 4); world.speak("Thank you.")
    except (B.Stop, KeyboardInterrupt, ValueError, RuntimeError, OSError) as e:
        print(f"\nstopped: {e or 'by hand'}. The arm holds where it is.")
    finally:
        if L:
            np.savez(folder / "log.npz", log=np.array(L.log)); (folder / "drops.json").write_text(json.dumps(dict(pics=[[round(float(v), 4) for v in p] for p in pics], lean=list(map(float, lean)))))
        if mic:
            try:
                mic.wait(8)
            except subprocess.TimeoutExpired:
                mic.terminate(); mic.wait(3)
        if world:
            world.close(); print("films, sound and log in", folder, "\nThe arm is still holding and warming up. When you stop: $PY rig.py rest --i-may-move-the-arm")
    if (folder / "sound.wav").exists() and (folder / "sound.wav").stat().st_size > 1000:
        report(folder)
    else:
        print("no sound was recorded:", (folder / "sound.txt").read_text()[:300] if (folder / "sound.txt").exists() else "")


def test():
    """made-up drops: 5 of them, bounciness .8 +- .015, servo hum and clatter in the sound, 10 % of the pictures lost, 3 % of size noise"""
    import tempfile
    rng = np.random.default_rng(4); rate = 48000; T = 30; x = rng.normal(0, 60, rate * T) + 120 * np.sin(2 * np.pi * 310 * np.arange(rate * T) / rate); d = json.loads(see.HERE.joinpath("shape.json").read_text()) if hasattr(see, "HERE") else json.loads(Path(__file__).with_name("shape.json").read_text())
    pad = see.Shape(*(d[k] for k in "fabe")).paddle(d["pose"]); up = np.cross(pad.fwd, pad.left); pics = []; true = []
    for i in range(5):
        t = 3 + 5 * i; v = np.sqrt(2 * G * rng.uniform(7, 11)); hits = [t]
        for _ in range(9):
            e = rng.normal(.8, .015); v = e * v; true.append(e); s = hits[-1]; T_ = 2 * v / G
            for p in np.arange(np.ceil(s * 30) / 30 + .009, s + T_, 1 / 30):
                z = v * (p - s) - G * (p - s) ** 2 / 2; P = pad.o + up * z + pad.fwd * .8 * (p - t); uvr = np.array([320 + pad.f * P[0] / P[2], 180 + pad.f * P[1] / P[2], pad.f * 2 / P[2] * rng.normal(1, .03)])
                if rng.random() > .1 and uvr[1] > uvr[2]:
                    pics.append((p + .31, *place(pad, uvr)))
            hits.append(s + T_)
        for h in hits:
            j = int(h * rate); q = np.arange(int(.012 * rate)); x[j:j + len(q)] += 5000 * np.exp(-q / (.0025 * rate)) * np.sin(2 * np.pi * 3800 * q / rate) * rng.uniform(.5, 1)
    for h in rng.uniform(0, T, 5):                                        # other knocks: the ball on the table, a box
        j = int(h * rate); q = np.arange(int(.02 * rate)); x[j:j + len(q)][:len(q)] += 4000 * np.exp(-q[:len(x[j:j + len(q)])] / (.006 * rate)) * np.sin(2 * np.pi * 2500 * q[:len(x[j:j + len(q)])] / rate)
    with tempfile.TemporaryDirectory() as f:
        with wave.open(f + "/sound.wav", "w") as w:
            w.setnchannels(1); w.setsampwidth(2); w.setframerate(rate); w.writeframes(np.clip(x, -32000, 32000).astype(np.int16).tobytes())
        Path(f, "drops.json").write_text(json.dumps(dict(pics=pics))); r = report(f)
    good = abs(np.median(r["e"]) - .8) < .01 and len(r["e"]) > 15 and abs(r.get("pull", 0) / G - 1) < .06; print("ok  " if good else "FAIL", "drops: bounciness and fall found"); return good


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[:1] == ["test"]:
        sys.exit(not test())
    if a and Path(a[0]).is_dir():
        if "--sound" in a:
            subprocess.run(["ffmpeg", "-v", "error", "-y", "-i", a[a.index("--sound") + 1], "-map", "0:a:0", "-ac", "1", "-ar", "48000", str(Path(a[0]) / "sound.wav")], check=True, stdin=subprocess.DEVNULL)
        sys.exit(report(a[0], phone="--sound" in a) is None)
    if "--i-may-move-the-arm" not in a:
        sys.exit(__doc__)
    main(a)
