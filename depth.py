"""Depth pictures from the Orbbec Astra Pro on the tripod (USB 2bc5:0403), without Orbbec's driver, which does not support it on a Mac.

    uv run --no-project --with pyusb --with numpy python depth.py --slope            # how the paddle leans against the table, deg
    uv run --no-project --with pyusb --with numpy python depth.py OUT.npy [pictures]    # raw pictures

The start-up commands were recorded from Orbbec's own driver by github.com/chintan-27/orbbec-astra-raw (MIT). The rest follows the PrimeSense
protocol the camera speaks: packets "RB" + type (71 first, 72 more, 75 last of a picture), 11 bits a pixel, and its formula from shift to depth.
"""
import json
import struct
import sys
import time
import warnings

import numpy as np

W, H, F = 640, 480, 577.0                # px; F from the 58 deg the depth camera sees across (nominal)
G = "474d"                               # every command: "GM", size in words, opcode, number, words
OPEN = ["0000 0000", "0000 2800", "0000 0100", "0000 0600 0300", "0000 0100", "0100 0400 0000", "0000 2500"]      # hello, versions
SET = [(0x12, 3), (0x13, 1), (0x14, 30), (0x16, 1), (0x02, 0), (0x17, 0), (0x06, 2), (0x37, 0), (0x01, 0)]        # 11 bits, 640x480, 30 a second, not mirrored, depth on


def device():
    import usb.backend.libusb1
    import usb.core
    import usb.util
    be = usb.backend.libusb1.get_backend(find_library=lambda _: "/opt/homebrew/lib/libusb-1.0.dylib"); dev = usb.core.find(idVendor=0x2BC5, idProduct=0x0403, backend=be)
    if dev is None:
        sys.exit("the depth camera is not connected")
    try:
        usb.util.claim_interface(dev, 0)
    except usb.core.USBError as e:
        sys.exit(f"the depth camera is in use or refuses: {e}")
    return dev


class Depth:
    def __init__(self):
        self.dev, self.n, self.said = device(), 0, []

    def ask(self, op, *words):
        self.dev.ctrl_transfer(0x40, 0, 0, 0, b"GM" + struct.pack("<HHH", len(words), op, self.n & 0xFFFF) + struct.pack(f"<{len(words)}H", *words), 1000); self.n += 1; r = b""
        for _ in range(50):
            r = bytes(self.dev.ctrl_transfer(0xC0, 0, 0, 0, 512, 1000))
            if len(r) >= 8:
                break
            time.sleep(.005)
        self.said.append((op, words, r)); return r

    def start(self):
        self.ask(0)                                                                         # hello
        for k, v in SET:
            self.ask(3, k, v)

    def stop(self):
        import usb.util
        try:
            self.ask(3, 6, 0)
        finally:
            usb.util.dispose_resources(self.dev)

    def shifts(self, n, limit=12):
        """n pictures of raw shifts (H, W)"""
        import usb.core
        out, buf, now, t = [], b"", {}, time.time()
        while len(out) < n and time.time() - t < limit:
            try:
                buf += bytes(self.dev.read(0x81, 1 << 16, timeout=1000))
            except usb.core.USBError:
                continue
            while (i := buf.find(b"RB")) >= 0 and len(buf) >= i + 12:
                code, size = buf[i + 3], struct.unpack_from(">H", buf, i + 6)[0]              # the size, header included, has its high byte first
                if buf[i + 2] or code not in (0x71, 0x72, 0x75) or not 12 <= size <= 0x2000:
                    buf = buf[i + 2:]; continue
                if len(buf) < i + size:
                    break
                body = buf[i + 12:i + size]; buf = buf[i + size:]
                if code == 0x71:
                    now = {"b": [body]}
                elif now:
                    now["b"].append(body)
                    if code == 0x75:
                        raw = b"".join(now["b"]); now = {}
                        self.size = len(raw)
                        if len(raw) >= W * H * 11 // 8:
                            b = np.unpackbits(np.frombuffer(raw[:W * H * 11 // 8], np.uint8)).reshape(-1, 11); out.append((b @ (1 << np.arange(10, -1, -1))).reshape(H, W))
            if len(buf) > 1 << 22:
                buf = b""
        return np.array(out)


def millimetres(s):
    """PrimeSense's formula, with the factory's usual numbers (all in cm: reference plane at 120, 0.1042 a pixel there, 7.5 between projector and camera)."""
    m = ((s - 800) / 4 - .375) * .1042; d = 10 * (m * 120 / (7.5 - m) + 120)
    return np.where((s <= 0) | (s >= 2040) | (d < 200) | (d > 5000), 0, d)


def points(d):
    """depth (H, W) mm -> (H, W, 3) cm in the camera's frame: right, down, away"""
    v, u = np.mgrid[:H, :W]; z = d / 10; return np.stack([(u - W / 2) / F * z, (v - H / 2) / F * z, z], -1)


def plane(P, near, rng, flat=None):
    """The flat surface most of the points P (N, 3) lie on, to within `near` cm -> unit normal towards the camera, a point of it, which points"""
    best = None
    for _ in range(300):
        a, b, c = P[rng.integers(0, len(P), 3)]; n = np.cross(b - a, c - a); k = np.linalg.norm(n)
        if k > 1 and (flat is None or abs(n @ flat) > .8 * k):                                # flat: only planes within 37 deg of this one's normal
            on = np.abs((P - a) @ (n / k)) < near; best = (on.sum(), on) if best is None or on.sum() > best[0] else best
    if best is None:
        return None, None, None
    on = best[1]
    for _ in range(4):
        m = P[on].mean(0); n = np.linalg.svd(P[on][::max(1, on.sum() // 5000)] - m, full_matrices=False)[2][2]; on = np.abs((P - m) @ n) < near
    return n * -np.sign(n[2]), m, on


def slope(d, high=(13, 30)):
    """depth picture (mm) -> how far the paddle leans against the table (deg: far edge down, the arm's left down), and facts to judge it by.
    The camera stands opposite the arm: towards the camera is forward, right in the picture is the arm's left."""
    rng = np.random.default_rng(0); P = points(d); ok = d > 0; low = ok.copy(); low[:int(H * .55)] = False; low[:, :60] = low[:, 590:] = False
    n, m, on = plane(P[low][::7], .5, rng); up = (P - m) @ n                                    # cm above the table
    fwd = -np.array([0, 0, 1.0]); fwd = fwd - n * (fwd @ n); fwd /= np.linalg.norm(fwd); left = np.cross(n, fwd)
    part = ok & (up > high[0]) & (up < high[1]); part[:, :150] = part[:, 500:] = False; Q = P[part]; k, c, f = plane(Q[::3], .4, rng, n)      # the cardboard wall behind the arm is flat too, and bigger
    if k is None:
        return np.full(2, np.nan), dict(points=0, rough_mm=99.0, table_rough_mm=99.0)
    lie = np.abs((Q - c) @ k) < .4; Q = Q[lie]
    mid = np.median(Q, 0); r = np.linalg.norm(Q - mid, axis=1); Q = Q[r < 6]; s = Q - Q.mean(0); A = np.stack([s @ fwd, s @ left, np.ones(len(s))], 1); h = s @ n; w, *_ = np.linalg.lstsq(A, h, rcond=None); rest = h - A @ w
    return np.degrees(np.arctan(-w[:2])), dict(points=len(Q), rough_mm=round(float(rest.std() * 10), 2), table_rough_mm=round(float(((P[low][::7][on] - m) @ n).std() * 10), 2), above_table_cm=round(float((Q.mean(0) - m) @ n), 1),
                                               size_cm=(round(float(np.ptp(A[:, 0])), 1), round(float(np.ptp(A[:, 1])), 1)), left_is_right=bool(left[0] > 0))


if __name__ == "__main__":
    if sys.argv[1] == "--slope":                                                            # for feel.py: one line of JSON
        c = Depth()
        try:
            c.start(); s = c.shifts(15, 6).astype(float)
        finally:
            c.stop()
        s[(s <= 0) | (s >= 2040)] = np.nan; warnings.simplefilter("ignore"); m = np.nanmedian(s, 0); m[np.isnan(s).mean(0) > .5] = np.nan; a, f = slope(millimetres(np.nan_to_num(m))); print(json.dumps(dict(slope=a.round(2).tolist(), pictures=len(s), **f))); sys.exit()
    out, n = sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 30
    c = Depth()
    try:
        c.start(); s = c.shifts(n)
    finally:
        c.stop()
    for op, w, r in c.said:
        print("asked", op, w, "->", r[:24].hex(" "))
    print("pictures", len(s), "bytes in the last one", getattr(c, "size", None))
    if len(s):
        np.save(out, s); print("raw shift: seen", (s[-1] < 2040).mean().round(2), "least, middle, most", *np.percentile(s[-1][s[-1] < 2040], (1, 50, 99)))
