"""How long the wrist camera's shutter stays open. Left to itself it takes 13 to 16 ms, and a falling ball is drawn as a streak twice as long as wide (28 Dec 2026).
macOS and OpenCV cannot set it, so exposure.c asks the camera over USB. It works while the camera is running.

    $PY exposure.py                 # what it is set to
    $PY exposure.py 5 60            # 5 ms, gain 60 (0 to 100)
    $PY exposure.py auto            # back to automatic
"""
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
FILE = HERE / "exposure.json"           # what `juggle.py expose` chose with a real ball
USUAL = 14.5                             # ms, automatic: 13.3 (11.6 to 15.1) by the length of 324 streaks, 15.7 by the camera's own word


def ask(*a):
    src, out = HERE / "exposure.c", HERE / "runs" / "exposure"
    if not out.exists() or out.stat().st_mtime < src.stat().st_mtime:
        out.parent.mkdir(exist_ok=True); subprocess.run(["clang", "-O1", "-o", str(out), str(src), "-framework", "IOKit", "-framework", "CoreFoundation"], check=True)
    r = subprocess.run([str(out), *(str(int(x)) for x in a)], capture_output=True, text=True, timeout=5)
    if r.returncode:
        raise OSError(f"the camera's shutter: {r.stdout.strip() or r.stderr.strip()}")
    m, e, g = map(int, r.stdout.split()); return dict(auto=m != 1, ms=e / 10, gain=g)


def fixed(ms, gain):
    """-> True if the camera took it"""
    s = ask(1, round(ms * 10), gain); return not s["auto"] and abs(s["ms"] - ms) < .06 and s["gain"] == int(gain)


def auto():
    ask(1, 157, 0); return ask(8)["auto"]


def chosen():
    return json.loads(FILE.read_text()) if FILE.exists() else None


def differs(now, margin, sight):
    """the picture is taken in the middle of the open time, so a shorter one is later than thought by half the difference; larger: how much larger the ball looks than on automatic"""
    return dict(margin=margin - (USUAL - now["ms"]) / 2000, sight=sight | dict(rs=1 - (1 - sight["rs"]) / now.get("larger", 1.0)))


if __name__ == "__main__":
    a = sys.argv[1:]
    if a:
        print("set" if (auto() if a[0] == "auto" else fixed(float(a[0]), int(a[1]) if len(a) > 1 else 0)) else "the camera did not take it")
    print(ask())
