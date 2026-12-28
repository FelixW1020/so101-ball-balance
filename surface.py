"""How bouncy is a surface? By ear: drop the ball, the time from knock to knock gives it away. The arm is not used, no port and no camera is opened.
    source ~/so101/config.sh; $PY surface.py NAME [seconds]      # records the microphone at the tripod, tells how much speed the ball keeps, and compares with the ones before
    $PY surface.py file.wav                                      # the same from a recording"""
from __future__ import annotations

import json
import subprocess
import sys
import time
import wave
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
from drops import G, MIC, knocks, series  # noqa: E402

OUT = Path(__file__).resolve().parent / "runs" / "surfaces"


def measure(wav):
    """-> [(speed at the landing cm/s, bounciness)] of all bounces but the first of a drop: how high the hand was is not known"""
    w = wave.open(str(wav)); rate = w.getframerate(); x = np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(float); out = []
    for _, gaps in series(knocks(x, rate)[:, 0]):
        out += [(float(G * a / 2), float(b / a)) for a, b in zip(gaps, gaps[1:])]
    return out


def tell(v):
    """what it is at 80 and 110 cm/s"""
    v = np.array(v); out = {}
    for at in (80, 110):
        k = np.abs(v[:, 0] - at) < 22
        if k.sum() >= 3:
            out[at] = (round(float(np.median(v[k, 1])), 3), int(k.sum()))
    return out


if __name__ == "__main__":
    a = sys.argv[1:] or sys.exit(__doc__)
    if a[0].endswith(".wav"):
        f = Path(a[0]); name = f.parent.name
    else:
        OUT.mkdir(parents=True, exist_ok=True); name = a[0]; f = OUT / f"{time.strftime('%m%d_%H%M%S')}_{name}.wav"; secs = float(a[1]) if len(a) > 1 else 20.0
        subprocess.run(["say", f"{name}. Drop the ball now, five times."]); r = subprocess.run(["ffmpeg", "-v", "error", "-y", "-f", "avfoundation", "-i", f":{MIC}", "-t", str(secs), "-ac", "1", str(f)], stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=secs + 15); subprocess.run(["say", "Thank you."])
        if not f.exists() or f.stat().st_size < 1000:
            sys.exit("no sound recorded: " + r.stderr[-300:])
    v = measure(f); print(f"{name}: {len(v)} bounces heard;", ", ".join(f"at {k} cm/s it keeps {e:.0%} of the speed ({n} bounces)" for k, (e, n) in tell(v).items()) if len(v) > 2 else "too few, drop it again from 10 to 20 cm")
    if not a[0].endswith(".wav"):
        f.with_suffix(".json").write_text(json.dumps(dict(name=name, bounces=v, at=tell(v)) if v else dict(name=name)))
