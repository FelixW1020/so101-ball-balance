"""Finds the ball in the wrist camera's picture and says where on the paddle it is, in cm.

The camera and the paddle are both fixed to the same hand, so the paddle always looks the same in the picture and the arm's
own motion does not matter. The ball is 40 mm across: how big it looks says how far away it is. Rolling it once round the rim
is therefore enough to work out where the paddle lies in the picture: no ruler, no printed marks.

    $PY see.py look [--ball white]        # one picture with what was found drawn in -> runs/look.jpg
    $PY see.py test                       # drawn pictures with a known answer
"""
from __future__ import annotations

import json
import subprocess
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
FILE = HERE / "paddle.json"
WRIST, SCENE = "USB2.0_CAM1", "Astra Pro HD Camera"
W, H = 640, 360                       # the picture is worked on at half of 1280x720, the camera's whole view
BALL = 2.0                            # cm, the ball's radius
F0 = 450.0                            # px: a first guess at the lens (about 70 degrees across); calibrate() corrects it
# On this wooden table the wood reaches saturation 126 at most (26 Dec 2026), and glare makes 13 % of the picture 'white'.
#            lowest hue, saturation, brightness ; highest     (OpenCV: hue 0-179)
COLOURS = {"orange": ((4, 150, 80), (24, 255, 255)), "white": ((0, 0, 165), (179, 70, 255)), "yellow": ((22, 110, 110), (38, 255, 255)),
           "sharp": ((8, 60, 88), (20, 190, 255))}      # the orange ball with the shutter open for 4 ms (28 Dec 2026; at 5 to 8 ms its underside looks like the rubber): hue 9-14, saturation 90-204, brightness 100-236. The table is darker (52-75), the rubber redder (hue 4-9, saturation over 177)


def index_of(name: str) -> int:
    """OpenCV numbers the cameras in the order of their unique ids; macOS renumbers when one is plugged in."""
    d = json.loads(subprocess.run(["system_profiler", "SPCameraDataType", "-json"], capture_output=True, text=True).stdout)
    ids = sorted((c["spcamera_unique-id"], c["_name"]) for c in d["SPCameraDataType"])
    for i, (_, n) in enumerate(ids):
        if n == name:
            return i
    sys.exit(f"camera {name} is not connected (found: {[n for _, n in ids]})")


def mask(img, colour="orange", dark=False):
    """Where the ball's colour is. Under the ring light the camera shows the orange ball pale and its top burnt out white (measured 27 Dec
    2026: hue 3-25, saturation 0-140, brightness over 240); the red rubber stays at hue -5 to -2, saturation over 100."""
    lo, hi = COLOURS[colour] if isinstance(colour, str) else colour
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV); m = cv2.inRange(hsv, np.array(lo), np.array(hi))
    if colour == "orange":                                               # dark: from 150 on, as in the shadow of a hand
        m |= cv2.inRange(hsv, np.array((2, 60, 150) if dark else (1, 0, 228)), np.array((28, 215, 255) if dark else (30, 175, 255))) | cv2.inRange(hsv, np.array((0, 0, 228)), np.array((179, 60, 255)))
    if colour == "sharp":                                                # its shaded lower side
        m |= cv2.inRange(hsv, np.array((10, 190, 88)), np.array((18, 225, 255)))
    return cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))


def ring(c, m, tries=150):
    """The ball's circle in an outline `c` of which a part belongs to something else as pale (bare wood, glare on the table), or None."""
    H, W = m.shape; p = c[:, 0].astype(float); p = p[(p[:, 0] > 1) & (p[:, 0] < W - 2) & (p[:, 1] > 1) & (p[:, 1] < H - 2)]
    if len(p) < 40:
        return None
    g = np.random.default_rng(len(p)); i = g.integers(0, len(p), (tries, 1)); far = g.integers(8, 60, (tries, 2)); q = p[np.hstack([i, i + far[:, :1], i + far.sum(1, keepdims=True)]) % len(p)]
    A = 2 * (q[:, 1:] - q[:, :1]); y = (q[:, 1:] ** 2).sum(2) - (q[:, :1] ** 2).sum(2); det = A[:, 0, 0] * A[:, 1, 1] - A[:, 0, 1] * A[:, 1, 0]; ok = np.abs(det) > 1
    A, y, det, q = A[ok], y[ok], det[ok], q[ok]
    mid = np.stack([(y[:, 0] * A[:, 1, 1] - y[:, 1] * A[:, 0, 1]) / det, (y[:, 1] * A[:, 0, 0] - y[:, 0] * A[:, 1, 0]) / det], 1); r = np.linalg.norm(q[:, 0] - mid, axis=1)
    ok = (r > 12) & (r < 90); mid, r = mid[ok], r[ok]
    if not len(r):
        return None
    d = np.abs(np.linalg.norm(p[None] - mid[:, None], axis=2) - r[:, None]); k = int(((d < 1.5).sum(1) / r).argmax()); mid, r = mid[k], r[k]
    for lim in (4.0, 3.5, 3.5):                                          # least squares on the points that lie on it. The ball looks a little oval
        on = p[np.abs(np.linalg.norm(p - mid, axis=1) - r) < lim]        # (49 to 53 px, off the lens's middle), so every direction counts the same
        if len(on) < 20:
            return None
        b = ((np.arctan2(*(on - mid).T[::-1]) / np.pi + 1) * 17.999).astype(int); w = (1 / np.bincount(b, minlength=36)[b]) ** .5
        s = np.linalg.lstsq(np.column_stack([2 * on, np.ones(len(on))]) * w[:, None], (on ** 2).sum(1) * w, rcond=None)[0]; mid, r = s[:2], float(np.sqrt(max(s[2] + s[:2] @ s[:2], 1)))
    round_ = len(np.unique(b)) / 36                                      # share of the circle that was seen
    disc = np.zeros((H, W), np.uint8); cv2.circle(disc, (int(round(mid[0])), int(round(mid[1]))), int(r - 2), 255, -1)
    full = cv2.countNonZero(disc & m) / max(cv2.countNonZero(disc), 1)
    return (mid[0], mid[1], r + .5) if 12 < r < 90 and round_ > .45 and full > .93 else None              # + .5: the outline runs through the outermost pixels' middles


def rubber(img):
    """Where the paddle's red rubber is, or None when the paddle in the picture is not red."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV); m = cv2.inRange(hsv, np.array((170, 75, 90)), np.array((179, 255, 255)))
    return m if cv2.countNonZero(m) > 3000 else None


def above(pad, side=11.0, along=12.0):
    """-> rule: is a ball seen there over the paddle, at any height, or at least near it (cm from its middle)?"""

    def rule(u, v, r):
        P = np.array([u - W / 2, v - H / 2, pad.f]) * BALL / r - pad.o; return abs(P @ pad.left) < side and abs(P @ pad.fwd) < along
    return rule


def find(img, colour="orange", near=None, dark=False, box=None, air=False):
    """img (H, W, 3) -> (u, v, radius) px of the ball, or None. near: (u, v, radius) it should be close to, if known.
    On a red paddle a ball must touch red: glare on the table, the pale wood and a second ball on the table do not.
    air: it may also fly. Then it has to be orange all over instead, and as big as a ball over the paddle looks (20 to 60 px).
    air may also be a rule (u, v, radius) -> does it count, such as `above(paddle)`: a wooden door is as orange as the ball when the room is lit."""
    if box:                                                              # only where a ball on the paddle can be: three times as fast
        o = find(img[box[1]:box[3], box[0]:box[2]], colour, near and (near[0] - box[0], near[1] - box[1], near[2]), dark, None, (lambda u, v, r: air(u + box[0], v + box[1], r)) if callable(air) else air)
        return o and (o[0] + box[0], o[1] + box[1], o[2])
    H, W = img.shape[:2]; m = mask(img, colour, dark); red = rubber(img); best = None
    low = np.flatnonzero((red > 0).sum(1) > 60).max(initial=0) if red is not None else H          # the row where the rubber ends, towards the hand
    for c in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]:
        if len(c) < 30 or min(cv2.boundingRect(c)[2:]) < 16:
            continue
        hull = cv2.convexHull(c); area = cv2.contourArea(hull)          # the hull closes over highlights and print on the ball
        (u, v), r = cv2.minEnclosingCircle(hull); fill = area / (np.pi * r * r)
        inside = not (u - r < 1 or u + r > W - 2 or v - r < 1 or v + r > H - 2)
        if 9 < r < 130 and inside and fill > .93 and cv2.contourArea(c) > .55 * area:
            M = cv2.moments(hull); o = M["m10"] / M["m00"], M["m01"] / M["m00"], np.sqrt(area / np.pi)
        else:                                                            # not round: the ball in front of something as pale, or no ball
            o = ring(c, m)
            if o is None:
                continue
        if air:
            d = np.zeros((H, W), np.uint8); cv2.circle(d, (int(round(o[0])), int(round(o[1]))), int(.8 * o[2]), 255, -1); b, g_, r_, _ = cv2.mean(img, d)
            if not 20 < o[2] < 60 or r_ - b < (40 if colour == "sharp" else 60) or o[1] > low - .3 * o[2] or callable(air) and not air(*o):
                continue
        elif red is not None:
            edge = np.zeros((H, W), np.uint8); cv2.circle(edge, (int(round(o[0])), int(round(o[1]))), int(o[2] + 6), 255, 7)
            if o[2] < 17 or o[1] > low - .3 * o[2] or cv2.countNonZero(edge & red) < .10 * 44 * o[2]:    # 44 r: about the area of that band
                continue
        score = o[2] if near is None else -np.hypot(o[0] - near[0], o[1] - near[1]) - 2 * abs(o[2] - near[2])
        if best is None or score > best[0]:
            best = (score, o)
    if best is None and colour == "orange" and not dark:
        return find(img, colour, near, True, None, air)
    return best and best[1]


RAYS = 64
_RAY, _FAR = np.stack([np.cos(np.arange(RAYS) * 2 * np.pi / RAYS), np.sin(np.arange(RAYS) * 2 * np.pi / RAYS)], 1), np.linspace(.55, 1.5, 58)


def edge(img, u, v, r):
    """The ball near (u, v, r) measured at its edge, for sharp pictures (shutter 4 ms) -> u, v, r, how many of 64 rays agree, or None. Along the rays the edge is where the ball's colour has fallen to half; through the points that agree goes
    a circle drawn out upright by its flight. Logo, tripod, fingers and the rubber below fall out as long as a quarter of the edge is clean. Halves the noise of the size: 2.9 -> 1.5 % (film of 28 Dec 2026, 14:46)"""
    long, n, i = 0.0, RAYS, np.arange(RAYS); H, W = img.shape[:2]
    for _ in range(2):                                                   # the second time from a better start
        p = cv2.remap(img, (u + r * _FAR[None] * _RAY[:, :1]).astype(np.float32), (v + r * _FAR[None] * _RAY[:, 1:]).astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(0, 0, 0)).astype(np.float32)
        s = cv2.blur(p[:, :, 1] + .5 * p[:, :, 2] - .5 * p[:, :, 0], (3, 1)); top, low = np.median(s[:, :12], 1), s[:, 20:].min(1); half = (top + low) / 2; under = s < half[:, None]; under[:, :8] = False; k = under.argmax(1); ok = (k > 8) & (top - low > 28); k = np.maximum(k, 1)
        a, b = s[i, k - 1], s[i, k]; far = (_FAR[k - 1] + np.clip((a - half) / np.maximum(a - b, 1e-3), 0, 1) * (_FAR[1] - _FAR[0])) * r; x, y = u + far * _RAY[:, 0], v + far * _RAY[:, 1]
        ok &= (y > 2) & (y < H - 3) & (x > 1) & (x < W - 2) & (s[i, np.maximum(k - 4, 0)] - s[i, np.minimum(k + 4, 57)] > .55 * (top - low))
        if ok.sum() < RAYS // 4:
            return None
        c = np.array([u, v, r, long]); hold = np.diag([1e-3, 1e-3, 1e-3, .6])
        for t in range(13):
            dx, dy = x - c[0], y - c[1]; q = np.maximum(np.abs(dy) - c[3], 0); d = np.maximum(np.hypot(dx, q), 1e-3); e = d - c[2]
            if t == 12:
                break
            w = ok / (1 + (e / (3.0 if t < 4 else 1.2)) ** 2) ** (1 if t < 4 else 1.5); J = np.stack([-dx / d, -np.sign(dy) * q / d, -np.ones(n), -q / d], 1); c = c - np.linalg.solve((J * w[:, None]).T @ J + hold, (J * w[:, None]).T @ e + np.array([0, 0, 0, .03 * c[3]])); c[3] = min(max(c[3], 0), .6 * c[2])
        if (ok & (np.abs(e) < 1.8)).sum() < RAYS // 4 or not .6 * r < c[2] < 1.5 * r:
            return None
        u, v, r, long = map(float, c)
    return u, v, r, int((ok & (np.abs(e) < 1.8)).sum())


def rim(img, u, v, r):
    o = edge(img, u, v, r); return o and o[:3]


def starts(m):
    """Circles (u, v, r) to begin the search for the edge with, from every patch of the ball's colour. Cut off by the upper edge, the ball goes on beyond it."""
    n, lab, st, _ = cv2.connectedComponentsWithStats(m); out = []
    for j in range(1, n):
        x, y, w, h, area = st[j]
        if area < 250 or w < 20 or h < 8:
            continue
        k = (lab[y:y + h, x:x + w] == j).astype(np.uint8)
        if h < 110 and w < 125:                                          # a patch of its own: the hull closes over logo and highlights
            full = np.zeros_like(k); cv2.fillPoly(full, [cv2.convexHull(cv2.findContours(k, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0][0])], 1); wide = full.sum(1)
            if y <= 1 and int(wide.argmax()) < 4:                        # only its lower part is seen: chord and depth give the circle
                c = float(wide[:3].max()); r = (c * c / 4 + h * h) / (2 * h); out.append((x + np.flatnonzero(full[min(1, h - 1)]).mean(), h - r, r))
            else:
                out += [(x + w / 2, y + h - w / 2, w / 2), (x + w / 2, y + h / 2, w / 2)]
        _, r, _, p = cv2.minMaxLoc(cv2.distanceTransform(cv2.copyMakeBorder(k, 1, 1, 1, 1, cv2.BORDER_CONSTANT, value=0), cv2.DIST_L2, 5)[1:-1, 1:-1])
        if r > 13:                                                       # its colour runs into the rubber's: the thickest place
            out += [(x + p[0], y + p[1], r + 1), (x + p[0], y + p[1], 1.35 * r)]
    return out


def sharp(img, air):
    """The ball in a sharp picture (shutter 4 ms), also cut off by the upper edge or touching the rubber's colour -> (u, v, r) or None: of all circles over the paddle (`air`, see `above`) filled with
    its colour the one with the most clean edge. In play it finds 581 of 733 pictures, `find` 472, some of them wrong (film of 28 Dec 2026, 15:14); the ball was out of sight in most of the others."""
    m = mask(img[:235], "sharp"); best = None                          # row 185: a ball on the paddle is at 160 at most; lower down lies the wooden table
    for s in starts(m):
        o = edge(img, *s) if 15 < s[2] < 80 else None
        if o is None or not 18 < o[2] < 62 or not -.3 * o[2] <= o[1] < 185 or not air(*o[:3]):
            continue
        d = np.zeros(img.shape[:2], np.uint8); cv2.circle(d, (int(round(o[0])), int(round(o[1]))), int(.8 * o[2]), 255, -1); b, _, r_, _ = cv2.mean(img, d); full = cv2.countNonZero(m & d[:235]) / max(cv2.countNonZero(d[:235]), 1)
        inside = np.count_nonzero(o[1] + o[2] * _RAY[:, 1] > 2)          # so many rays end in the picture
        if r_ - b < 40 or full < .72 or o[3] < .42 * inside and full < .93:
            continue
        score = o[3] * o[2] ** .5
        if best is None or score > best[0]:
            best = score, o[:3]
    return best and best[1]


def streak(m, u, v, r):
    """The ball in the mask `m` at (u, v, r) as it is drawn while it moves -> its top and bottom row and its width, or None. The camera's exposure draws a falling ball up to twice as high as wide"""
    H, W = m.shape; x, y = int(u), int(v)
    if not (0 <= y < H and 0 <= x < W):
        return None
    a, b = max(int(u - .35 * r), 0), min(int(u + .35 * r), W - 1); s = np.count_nonzero(m[:, a:b + 1], axis=1) * 2 > b + 1 - a
    if not s[y]:
        return None
    up, dn = np.flatnonzero(~s[:y]), np.flatnonzero(~s[y + 1:]); t = up[-1] + 1 if len(up) else 0; e = y + dn[0] if len(dn) else H - 1; q = m[t:e + 1] > 0; q = q[q[:, x]]
    if not len(q):
        return None
    no = np.zeros((len(q), 1), bool); w = np.sort(np.argmin(np.hstack([q[:, x:], no]), 1) + np.argmin(np.hstack([q[:, x::-1], no]), 1) - 1); return float(t), float(e + 1), float(np.median(w[-max(len(w) // 3, 1):]))


class Paddle:
    """Pixels <-> cm on the paddle. All in the camera's frame (right, down, away), cm: `o` the ball's middle when it lies in the middle
    of the paddle, `fwd` and `left` the paddle's own directions."""

    def __init__(self, f, o, fwd, left, half=(7.5, 7.5), colour="orange"):
        self.f, self.o, self.fwd, self.left = float(f), *(np.asarray(a, float) for a in (o, fwd, left))
        self.half, self.colour = tuple(map(float, half)), colour

    def save(self, **more):
        FILE.write_text(json.dumps(dict(f=self.f, o=self.o.tolist(), fwd=self.fwd.tolist(), left=self.left.tolist(), half=self.half, colour=self.colour,
                                        made=time.strftime("%Y-%m-%d %H:%M:%S"), **more), indent=1) + "\n")

    @classmethod
    def load(cls):
        if not FILE.exists():
            sys.exit("no paddle.json yet: run `balance.py calibrate` with the paddle in the jaws")
        d = json.loads(FILE.read_text()); return cls(*(d[k] for k in ("f", "o", "fwd", "left", "half", "colour")))

    def pixel(self, xy):
        """cm on the paddle (..., 2) -> u, v, radius (..., 3)"""
        P = self.o + np.asarray(xy, float) @ np.stack([self.fwd, self.left]); Z = P[..., 2]
        return np.stack([W / 2 + self.f * P[..., 0] / Z, H / 2 + self.f * P[..., 1] / Z, self.f * BALL / np.sqrt(np.maximum(Z ** 2 - BALL ** 2, 1e-6))], -1)

    def box(self, reach=9.0):
        """The part of the picture (left, top, right, bottom) in which a ball on the paddle can be."""
        a = np.linspace(0, 2 * np.pi, 40); p = self.pixel(reach * np.stack([np.cos(a), np.sin(a)], 1)); lo, hi = (p[:, :2] - p[:, 2:]).min(0), (p[:, :2] + p[:, 2:]).max(0)
        return int(max(lo[0], 0)), int(max(lo[1], 0)), int(min(hi[0], W)), int(min(max(hi[1], H * .58), H))

    def place(self, uvr):
        """u, v, radius -> cm on the paddle, and how badly the three disagree (px). Position and size are used together."""
        uvr = np.asarray(uvr, float); ray = np.array([uvr[0] - W / 2, uvr[1] - H / 2, self.f]); n = np.cross(self.fwd, self.left)
        d = ray @ n; P = ray * (self.o @ n) / d if abs(d) > 1e-6 else self.o; far = self.f * BALL / uvr[2]
        if not 0 < P[2] < 3 * far:
            P = ray / self.f * far
        x = np.array([(P - self.o) @ self.fwd, (P - self.o) @ self.left]); w = np.array([1, .3, 1])      # the size says how far out it is; the height in the picture moves 1.4 cm for every deg the paddle droops in the jaws
        for _ in range(4):
            r = (uvr - self.pixel(x)) * w; J = np.stack([(self.pixel(x + e) - self.pixel(x - e)) / .02 for e in (np.array([.01, 0]), np.array([0, .01]))], 1) * w[:, None]
            x = x + np.linalg.lstsq(J, r, rcond=None)[0]
        return x, float(np.abs((uvr - self.pixel(x)) * w).max())


def height(pad, uvr):
    """cm the ball hangs over the paddle, from its place in the picture and its size: a ball still in the hand is not on the paddle yet."""
    P = np.array([uvr[0] - W / 2, uvr[1] - H / 2, pad.f]) * BALL / uvr[2]; return float((P - pad.o) @ np.cross(pad.fwd, pad.left))


def calibrate(obs, colour="orange", round_=1.0) -> tuple[Paddle, dict]:
    """obs (N, 3): u, v, radius of a ball rolled over the paddle and all round its rim. round_: the rim's length (away from the arm)
    over its width; it fixes the lens, which the ball's size alone cannot."""
    obs = np.asarray(obs, float)
    if len(obs) < 100:
        raise ValueError(f"only {len(obs)} pictures with a ball; at least 100 are needed")

    def lie(f):
        Z = np.sqrt((f * BALL / obs[:, 2]) ** 2 + BALL ** 2); P = np.stack([(obs[:, 0] - W / 2) * Z / f, (obs[:, 1] - H / 2) * Z / f, Z], 1); ok = np.ones(len(P), bool)
        for _ in range(6):
            o = P[ok].mean(0); n = np.linalg.svd(P[ok] - o, full_matrices=False)[2][2]; d = (P - o) @ n; ok = np.abs(d) < max(.25, 2.5 * np.median(np.abs(d)) * 1.48)
        if n[1] > 0:
            n = -n                                                       # up, out of the paddle: against the picture's down
        fwd = np.array([0, 0, 1.0]) - n[2] * n; fwd /= np.linalg.norm(fwd); left = np.cross(n, fwd)
        pad = Paddle(f, o, fwd, left, colour=colour); xy = np.array([pad.place(x)[0] for x in obs[ok][::max(1, ok.sum() // 400)]])
        lo, hi = np.quantile(xy, .01, 0), np.quantile(xy, .99, 0)
        return pad, (lo + hi) / 2, (hi - lo) / 2, float(np.std(d[ok])), float(ok.mean())
    a, b = F0 * .5, F0 * 2.2                                             # a longer lens makes the paddle look longer
    for _ in range(18):
        f = (a * b) ** .5; half = lie(f)[2]
        a, b = (f, b) if half[0] / half[1] < round_ else (a, f)
    pad, mid, half, rough, used = lie(f); pad.o = pad.o + mid @ np.stack([pad.fwd, pad.left]); pad.half = tuple(half)
    n = np.cross(pad.fwd, pad.left)
    facts = dict(lens_px=round(f), half_length_cm=round(half[0], 1), half_width_cm=round(half[1], 1), off_flat_cm=round(rough, 2), used=round(used, 2),
                 camera_above_cm=round(float(abs(pad.o @ n)) + BALL, 1), camera_behind_cm=round(float(pad.o @ pad.fwd), 1))
    return pad, facts


def outline(img):
    """The edge of the red rubber (N, 2) px, or None. Only the bright red: the cloth behind the paddle is red too."""
    m = cv2.inRange(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), np.array((168, 75, 170)), np.array((179, 255, 255))); cs = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
    c = max(cs, key=cv2.contourArea, default=None)
    return c[:, 0].astype(float) if c is not None and cv2.contourArea(c) > 5000 else None


def skinny(img):
    """Where the upper part of the picture has the colour of skin"""
    h = cv2.cvtColor(img[:115], cv2.COLOR_BGR2HSV); return cv2.inRange(h, np.array((0, 45, 140)), np.array((12, 190, 255))) | cv2.inRange(h, np.array((165, 45, 140)), np.array((179, 190, 255)))


def hand(img):
    """How many pixels of the upper part of the picture look like skin (nobody there: under 1600; a hand on the ball: 5000 and more)."""
    return cv2.countNonZero(skinny(img))


class Hand:
    """The same while the camera holds still: what has kept its place for 2.5 s is furniture (28 Dec 2026: with more light in the room the wooden
    bowls and a carton behind the table made 2700 pixels, and the arm waited three minutes for a hand to go away)"""

    def __init__(self):
        self.old = []

    def __call__(self, t, img):
        """-> pixels of skin that is not furniture, or None as long as that is not known"""
        m = skinny(img); self.old = [(s, o) for s, o in self.old if s > t - 2.9] + [(t, m)]
        if t - self.old[0][0] < 2.5:
            return None
        fixed = (np.mean([o > 0 for _, o in self.old], 0) > .4).astype(np.uint8); return cv2.countNonZero(cv2.morphologyEx(cv2.bitwise_and(m, m, mask=1 - cv2.dilate(fixed, np.ones((9, 9), np.uint8))), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)))


class Shape:
    """The rubber of this paddle: an oval `a` cm long (from its middle to the far end) and `b` wide, cut straight `e` cm before its middle.
    With that known, one picture of the empty paddle says where it lies: after every new grip, and whenever it has slipped."""
    KEYS = "pitch", "roll", "h", "X", "Z", "head"

    def __init__(self, f, a, b, e):
        self.f, self.a, self.b, self.e = f, a, b, e
        t = np.linspace(0, 2 * np.pi, 361); q = np.stack([a * np.cos(t), b * np.sin(t)], 1); q = q[q[:, 0] > -e]; y = b * np.sqrt(1 - (e / a) ** 2)
        self.rim = np.vstack([q, np.stack([np.full(41, -e), np.linspace(-y, y, 41)], 1)])

    def axes(self, x):
        t, r, h = np.deg2rad([x[0], x[1], x[5]]); n = np.array([np.sin(r) * np.cos(t), -np.cos(r) * np.cos(t), -np.sin(t)]); fw = np.array([0, 0, 1.0]) - n[2] * n; fw /= np.linalg.norm(fw); lf = np.cross(n, fw)
        F, L = np.cos(h) * fw + np.sin(h) * lf, -np.sin(h) * fw + np.cos(h) * lf; return n, F, L, fw * x[4] + lf * x[3] - n * x[2]

    def drawn(self, x):
        n, F, L, o = self.axes(x); P = o + self.rim @ np.stack([F, L]); return np.stack([W / 2 + self.f * P[:, 0] / P[:, 2], H / 2 + self.f * P[:, 1] / P[:, 2]], 1)

    def fit(self, c, x0=(22, -2, 5.6, -1.6, 18.3, -6)):
        """outline -> pose, mean distance of the outline from the drawn one (px)"""
        c = c[::2]; x = np.array(x0, float); step = np.array([.05, .05, .02, .02, .05, .05])

        def off(x):
            q = self.drawn(x); d = q[None] - c[:, None]; j = (d ** 2).sum(2).argmin(1); a, b = q[j - 1], q[(j + 1) % len(q)]; t = b - a; k = np.stack([-t[:, 1], t[:, 0]], 1) / np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-6)
            return ((c - q[j]) * k).sum(1)
        damp = 1e-2
        for _ in range(40):
            r = off(x); w = 1 / np.maximum(1, np.abs(r) / 1.5); J = np.stack([(off(x + e) - off(x - e)) / (2 * e.sum()) for e in np.diag(step)], 1); A = J.T @ (J * w[:, None]); d = -np.linalg.solve(A + damp * np.diag(np.diag(A) + 1e-9), J.T @ (r * w))
            y = x + np.clip(d, -4, 4); damp = damp * .4 if np.abs(off(y)).clip(0, 3).sum() < np.abs(r).clip(0, 3).sum() else damp * 6; x = y if damp < 1e3 and np.abs(off(y)).clip(0, 3).sum() < np.abs(r).clip(0, 3).sum() else x
            if damp > 1e3 or np.abs(d).max() < 1e-3:
                break
        return x, float(np.abs(off(x)).mean())

    def paddle(self, x):
        n, F, L, o = self.axes(x); return Paddle(self.f, o + F * (self.a - self.e) / 2 + n * BALL, F, L, ((self.a + self.e) / 2, self.b))


def lean_change(old, new):
    """deg by which the paddle leans more (far edge down, arm's left down) in `new` than in `old`, both seen by the same camera on the hand."""
    n0, n1 = (np.cross(p.fwd, p.left) for p in (old, new)); return np.degrees([np.arcsin(np.clip((n1 - n0) @ old.fwd, -1, 1)), np.arcsin(np.clip((n1 - n0) @ old.left, -1, 1))])


class Eye(threading.Thread):
    """Reads one camera, finds the ball in every picture. `.out` = (picture number, s when it reached the computer, (u, v, r) or None)."""

    def __init__(self, name=WRIST, colour="orange", film: Path | None = None, look=True):
        super().__init__(daemon=True)
        self.cap = cv2.VideoCapture(index_of(name), cv2.CAP_AVFOUNDATION)
        for k, v in ((cv2.CAP_PROP_FRAME_WIDTH, 1280), (cv2.CAP_PROP_FRAME_HEIGHT, 720), (cv2.CAP_PROP_FPS, 30)):
            self.cap.set(k, v)
        self.colour, self.look, self.near, self.box, self.red, self.air, self.streak = colour, look, None, None, False, False, False      # red: no ball unless the red rubber is seen too; air: the ball may fly
        self.out, self.img, self.stopping, self.n, self.times, self.skin = None, None, False, 0, [], 0
        self.film = cv2.VideoWriter(str(film), cv2.VideoWriter_fourcc(*"avc1"), 30, (1280, 720)) if film else None

    def run(self):
        bad = 0
        while not self.stopping and bad < 100:
            ok, f = self.cap.read(); t = time.perf_counter()
            if not ok:
                bad += 1; continue
            bad = 0
            if f.shape[1::-1] != (1280, 720):
                f = cv2.resize(f, (1280, 720))
            small = cv2.resize(f, (W, H), interpolation=cv2.INTER_AREA)
            self.n += 1; self.times.append(t); self.img = small; self.skin = hand(small) if self.look else 0; whole = self.colour == "sharp" and callable(self.air)
            o = None if not self.look or self.red and rubber(small) is None else sharp(small, self.air) if whole else find(small, self.colour, self.near, box=self.box, air=self.air)
            if whole or not o:
                pass
            elif self.colour == "sharp":
                o = rim(small, *o[:3]) or o
            elif self.streak:                                        # + top, bottom, width of what the moving ball draws
                o = (*o, *(streak(mask(small[:235], self.colour), *o) or ()))
            self.out = (self.n, t, o)
            if self.film:
                self.film.write(f)                                       # after publishing, so filming does not delay the ball
        self.cap.release()
        if self.film:
            self.film.release()

    def stop(self):
        self.stopping = True; self.join(timeout=5)


def drawn(pad: Paddle, xy, rng, back=None, colour=(20, 120, 245), noise=4.0):
    """A pretend picture: dark round paddle, shaded ball, camera noise."""
    img = np.full((H, W, 3), (105, 150, 185), np.uint8) if back is None else back.copy()
    n = np.cross(pad.fwd, pad.left); a = np.linspace(0, 2 * np.pi, 90)
    rim = pad.o - n * BALL + 7.6 * (np.cos(a)[:, None] * pad.fwd + np.sin(a)[:, None] * pad.left); rim = rim[rim[:, 2] > 2]
    cv2.fillPoly(img, [np.stack([W / 2 + pad.f * rim[:, 0] / rim[:, 2], H / 2 + pad.f * rim[:, 1] / rim[:, 2]], 1).round().astype(np.int32)], (28, 26, 26), cv2.LINE_AA)
    P = pad.o + np.asarray(xy) @ np.stack([pad.fwd, pad.left])
    y, x = np.mgrid[0:H, 0:W]; ray = np.stack([(x - W / 2) / pad.f, (y - H / 2) / pad.f, np.ones((H, W))], -1)            # the sphere, ray by ray
    b = ray @ P; q = (ray ** 2).sum(-1); disc = b ** 2 - q * (P @ P - BALL ** 2); hit = disc > 0
    s = (b[hit] - np.sqrt(disc[hit])) / q[hit]; normal = (ray[hit] * s[:, None] - P) / BALL; light = np.clip(normal @ np.array([-.3, -.85, -.45]), 0, 1)
    img[hit] = np.clip(np.array(colour) * (.45 + .6 * light[:, None]) + 200 * light[:, None] ** 40, 0, 255)
    return np.clip(cv2.GaussianBlur(img, (3, 3), 0) + rng.normal(0, noise, img.shape), 0, 255).astype(np.uint8)


def pretend_paddle(f=430.0, up=6.5, behind=20.0, down=16.0):
    """Camera `up` cm above the paddle and `behind` its middle, looking `down` degrees below level."""
    c, s = np.cos(np.deg2rad(down)), np.sin(np.deg2rad(down)); h = up - BALL
    turn = lambda fwd, left, high: np.array([-left, -high * c + fwd * s * -1, fwd * c - high * s])      # paddle directions -> camera (right, down, away)
    return Paddle(f, turn(behind, 0, -h), turn(1, 0, 0), turn(0, 1, 0))


def test_sharp():
    """`sharp` on drawn pictures: a pale ball before a dark room over red rubber; whole, with a logo, cut off by the upper edge, close to the rubber, drawn out by its flight, and no ball at all"""
    rng = np.random.default_rng(0); bad = []; anywhere = lambda u, v, r: True

    def scene(u=None, v=0.0, r=30.0, logo=False, long=0):
        big = np.full((720, 1280, 3), (22, 26, 30), np.uint8); cv2.ellipse(big, (660, 400), (290, 110), 0, 0, 360, (70, 72, 175), -1); cv2.rectangle(big, (960, 440), (1280, 720), (120, 150, 170), -1)
        if u is not None:
            ball = np.zeros((720, 1280), np.float32)
            for d in np.linspace(-long, long, 9):
                one = np.zeros((720, 1280), np.float32); cv2.circle(one, (int(16 * 2 * u), int(16 * 2 * (v + d))), int(16 * 2 * r), 1.0, -1, cv2.LINE_AA, 4); ball += one / 9
            paint = np.array((95, 150, 215), np.float32); big = (big * (1 - ball[..., None]) + paint * ball[..., None]).astype(np.uint8)
            if logo:
                cv2.rectangle(big, (int(2 * u - 34), int(2 * v + 4)), (int(2 * u - 6), int(2 * v + 32)), (25, 25, 25), -1)
        img = cv2.resize(cv2.GaussianBlur(big, (0, 0), 2), (640, 360), interpolation=cv2.INTER_AREA).astype(float); return np.clip(img + rng.normal(0, 3, img.shape), 0, 255).astype(np.uint8)
    for name, a, px, size in (("whole", dict(u=350, v=90, r=30), 1.0, .03), ("logo", dict(u=350, v=90, r=30, logo=True), 1.0, .03), ("cut off, .7 left", dict(u=340, v=16, r=40), 2.0, .05), ("cut off, .5 left", dict(u=340, v=0, r=40), 4.0, .10), ("over the rubber", dict(u=330, v=140, r=24), 1.5, .06), ("flying", dict(u=350, v=90, r=30, long=4), 1.5, .06)):
        o = sharp(scene(**a), anywhere)
        if o is None or np.hypot(o[0] - a["u"], o[1] - a["v"]) > px or abs(o[2] / a["r"] - 1) > size:
            bad.append((name, o))
    if sharp(scene(), anywhere):
        bad.append(("no ball", sharp(scene(), anywhere)))
    if sharp(scene(350, -24, 30), anywhere):                             # a sliver: too little to say how large it is
        bad.append(("a sliver", "counted"))
    if sharp(scene(560, 215, 32), anywhere):
        bad.append(("on the table", "counted"))
    if sharp(scene(350, 90, 30), lambda u, v, r: False):
        bad.append(("not over the paddle", "counted"))
    print("FAIL" if bad else "ok  ", "sharp pictures: whole, logo, cut off, over the rubber, flying, none", bad or ""); return not bad


def test():
    rng = np.random.default_rng(0); true = pretend_paddle(); back = None
    if len(sys.argv) > 2:
        back = cv2.resize(cv2.imread(sys.argv[2]), (W, H))
    t = np.linspace(0, 1, 260); r = np.where(t < .6, 7.2, 7.2 * np.abs(np.cos(9 * t))); a = 2 * np.pi * t * 4
    path = np.stack([r * np.cos(a), r * np.sin(a)], 1); obs, took = [], []
    for xy in path:
        img = drawn(true, xy, rng, back); t0 = time.perf_counter(); o = find(img); took.append(time.perf_counter() - t0); obs.append(o)
    got = np.array([o is not None for o in obs]); err = np.array([np.subtract(o, true.pixel(x)) for o, x in zip(obs, path) if o])
    print(f"ball found in {got.mean():.0%} of {len(path)} drawn pictures, {1000 * np.median(took):.1f} ms each; off by {np.abs(err).mean(0).round(2)} px (across, down, radius)")
    pad, facts = calibrate([o for o in obs if o]); print("calibration:", facts, f"(true lens {true.f:.0f}, camera 6.5 up, 20 behind)")
    e = np.array([pad.place(o)[0] - x for o, x in zip(obs, path) if o]); print(f"place on the paddle: off by {np.abs(e).mean(0).round(2)} cm on average, {np.abs(e).max(0).round(2)} at worst (forward, left)")
    print("round trip:", np.abs(np.array([true.place(true.pixel(x))[0] - x for x in path])).max().round(6))
    cv2.imwrite(str(HERE / "runs" / "drawn.jpg"), np.hstack([drawn(true, x, rng, back) for x in ((0, 0), (6, 4))]))
    empty = drawn(true, (0, 400), rng, back); print("no ball in the picture ->", find(empty))
    return got.mean() > .97 and np.abs(e).mean() < .3


if __name__ == "__main__":
    (HERE / "runs").mkdir(exist_ok=True); cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd == "test":
        sys.exit(0 if all([test(), test_sharp()]) else 1)
    elif cmd == "look":
        c = sys.argv[sys.argv.index("--ball") + 1] if "--ball" in sys.argv else "orange"; e = Eye(colour=c); e.start(); time.sleep(1.5); img, o = e.img.copy(), e.out; e.stop()
        print("found (across, down, radius px):", o[2])
        if o[2]:
            cv2.circle(img, (int(o[2][0]), int(o[2][1])), int(o[2][2]), (0, 255, 0), 1)
        cv2.imwrite(str(HERE / "runs" / "look.jpg"), img); print(HERE / "runs" / "look.jpg")
    else:
        sys.exit(__doc__)
