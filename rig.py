"""The follower arm with a paddle in its jaws. Slow moves, takeover without a jump, stop when a joint is blocked.
Taken from the Geometry Dash project's arm.py (used on this arm since 21 Dec 2026), without the stylus parts.

    source ~/so101/config.sh
    $PY rig.py status                              # read-only
    $PY rig.py present --i-may-move-the-arm --jaws-are-empty     # to the balancing pose, jaws open: put the handle in
    $PY rig.py grip --i-may-move-the-arm           # close until the jaws meet the handle, then a little more
    $PY rig.py level --i-may-move-the-arm          # (again) to the balancing pose, jaws untouched
    $PY rig.py release --i-may-move-the-arm        # open the jaws: hold the paddle first
    $PY rig.py rest --i-may-move-the-arm           # paddle stays in: stand it upright above the base, fold, shoulder and elbow motors off
    $PY rig.py park --i-may-move-the-arm --jaws-are-empty        # fold and switch the motors off

Every command but `park` leaves the arm holding, and nothing watches the heat then: park it between sessions (the elbow
reached 63 C in an hour with only a pencil, 24 Dec 2026). Left and right are the arm's.
"""
from __future__ import annotations

import os
import sys
import time
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from kin import ARM, CALIB, JOINTS, K, fk, limits, solve, to_deg, to_raw  # noqa: E402

FLAG, EMPTY = "--i-may-move-the-arm", "--jaws-are-empty"
POSE = (22.0, 0.0, 20.0)           # fingertips: cm forward, left, above the table. The paddle's middle is about 12 cm further out
ROLL_LEVEL = 16.0                  # deg of wrist roll with the jaws opening sideways, so the blade lies flat (measured 21 Dec 2026)
UNFOLD = {"shoulder_lift": -60.0, "elbow_flex": 60.0, "wrist_flex": 20.0}
UPRIGHT = (0.0, -96.0, 72.0, -70.0)         # what the jaws hold points straight up, above the base
SPEED, RATE, BEHIND, HOT, WARM = 280, 50, 170, 60, 55   # raw units/s, Hz, raw units, C: stop at HOT, do not start at WARM (the motors switch themselves off at 70, and the arm falls)
OPEN = 0.70                        # share of the jaws' range for a handle about 3 cm wide


def middle(reads):
    return {j: sorted(r[j] for r in reads)[len(reads) // 2] for j in reads[0]}


class Thrice:
    """The bus, but every position is the middle of three readings: for the shared folding code, which trusts a single one."""

    def __init__(self, bus):
        self._bus = bus

    def __getattr__(self, name):
        return getattr(self._bus, name)

    def sync_read(self, what, *a, **k):
        return middle([self._bus.sync_read(what, *a, **k) for _ in range(3)]) if what == "Present_Position" else self._bus.sync_read(what, *a, **k)


class Arm:
    def __init__(self):
        from so101_core import park as P
        port = os.environ.get("FOLLOWER_PORT") or sys.exit("run `source ~/so101/config.sh` first")
        self.P, self.bus, self.goal = P, P.connect(port), {}

    def raw(self):
        """The joints. A reading that does not fit the goals is believed only as the middle of three: one wrong one, copied into
        the goals by a stop, would throw the arm."""
        r = self.P.read_pose(self.bus)
        if self.goal and all(abs(r[j] - self.goal[j]) <= BEHIND for j in ARM):
            return r
        return middle([r, self.P.read_pose(self.bus), self.P.read_pose(self.bus)])

    def temps(self):
        return {j: int(v) for j, v in self.bus.sync_read("Present_Temperature", normalize=False, num_retry=3).items()}

    def hot(self, limit=HOT):
        """Joints at `limit` or more in three reads in a row (single wrong reads happen)."""
        t = self.temps(); bad = {j for j, v in t.items() if v >= limit}
        for _ in range(2):
            if bad:
                time.sleep(.02); t = self.temps(); bad &= {j for j, v in t.items() if v >= limit}
        return {j: t[j] for j in bad}

    def start(self):
        """Take over without a jump: joints that hold keep their goals, joints that are off are aimed at where they are."""
        warm = self.hot(WARM)
        if warm:
            raise RuntimeError(f"too warm to start: {warm} C. Take the paddle out and park the arm for a while")
        on = {j: int(v) for j, v in self.bus.sync_read("Torque_Enable", normalize=False, num_retry=3).items()}
        goal = {j: int(v) for j, v in self.bus.sync_read("Goal_Position", normalize=False, num_retry=3).items()}; now = self.raw()
        self.goal = {j: goal[j] if on[j] == 1 else now[j] for j in JOINTS}
        self.write(self.goal, 3)
        if not all(v == 1 for v in on.values()):
            self.bus.enable_torque(num_retry=3)
        d = to_deg(self.goal)
        if d[1] < -90 and d[2] > 80 and d[3] < -70:                # folded: stand up first, as `rest` came down. By way of UNFOLD a paddle's far end came within 5 cm of the table
            self.move(dict(zip(ARM, (*UPRIGHT, d[4]))), "standing up", least=4.0)

    def write(self, goal, tries=0):
        self.bus.sync_write("Goal_Position", goal, normalize=False, num_retry=tries)

    def move(self, deg, label="", speed=SPEED, least=.8, raw=None):
        a = dict(self.goal); b = {**a, **(raw if raw is not None else to_raw(deg.values(), list(deg)))}
        n = int(max(least, 1.5 * max(abs(b[j] - a[j]) for j in JOINTS) / speed) * RATE); t0 = time.perf_counter()
        for k in range(1, n + 1):
            s = k / n; s = s * s * (3 - 2 * s); self.goal = {j: round(a[j] + (b[j] - a[j]) * s) for j in JOINTS}
            try:
                self.write(self.goal)
            except Exception:  # noqa: BLE001  one lost packet: the next one catches up
                pass
            if k % 10 == 0:
                now = self.raw(); late = {j: now[j] - self.goal[j] for j in ARM if abs(now[j] - self.goal[j]) > BEHIND}
                if late:
                    self.goal = {**now, "gripper": self.goal["gripper"]}; self.write(self.goal, 3)       # the jaws keep their squeeze
                    raise RuntimeError(f"stopped ({label}): blocked or too heavy, behind by {late} raw units")
            time.sleep(max(0.0, t0 + k / RATE - time.perf_counter()))
        time.sleep(.3)

    def level(self):
        """To the balancing pose, then the wrist up by as much as the arm hangs under the weight, until the fingers read level."""
        want = to_raw([*solve(*POSE, 0.0), ROLL_LEVEL], ARM); wrist = want["wrist_flex"]
        if any(abs(self.goal[j] - want[j]) > 3 for j in ARM[:3]) or abs(self.goal["wrist_flex"] - wrist) > 20 * K:
            self.move(None, "to the balancing pose", raw=want)
        for _ in range(4):
            d = to_deg(self.raw()); off = {"wrist_flex": fk(d[:5])[0][2], "wrist_roll": d[4] - ROLL_LEVEL}
            if max(map(abs, off.values())) < .5:
                break
            to = {j: self.goal[j] - round(v * K) for j, v in off.items()}
            if abs(to["wrist_flex"] - wrist) > 20 * K or abs(to["wrist_roll"] - want["wrist_roll"]) > 6 * K:
                raise RuntimeError(f"the fingers are {off} deg off level and more than the wrist should make up for: paddle too heavy, or something in the way")
            self.move(None, "levelling", least=.6, raw=to)

    def jaws(self, share):
        lo, hi = CALIB["gripper"]["range_min"], CALIB["gripper"]["range_max"]
        self.move(None, "jaws", speed=200, raw={"gripper": int(np.clip(lo + share * (hi - lo), lo + 10, hi - 30))})

    def grip(self, squeeze=45):
        lo = CALIB["gripper"]["range_min"]; g = self.goal["gripper"]; behind = 0
        while g > lo + 10:
            g -= 6; self.goal["gripper"] = g; self.write({"gripper": g}); time.sleep(.03)
            now = int(self.bus.sync_read("Present_Position", ["gripper"], normalize=False, num_retry=3)["gripper"])
            behind = behind + 1 if now - g > 40 else 0
            if behind >= 4:
                self.goal["gripper"] = max(lo + 10, now - squeeze); self.write({"gripper": self.goal["gripper"]}, 3)
                return now
        raise RuntimeError("the jaws closed without meeting a handle")

    def rest(self):
        """With the paddle in the jaws: up, then back onto the arm's own stops (as the drawing project does with its pencil). The base, shoulder and
        elbow motors go off and cool. The wrist stays on: it holds the paddle upright, which takes next to no force; limp it might tip over."""
        roll = to_deg(self.goal)[4]
        self.move(dict(zip(ARM, (*UPRIGHT, roll))), "upright", least=6.0)
        lift, elbow = limits("shoulder_lift")[0], limits("elbow_flex")[1]
        self.move({"shoulder_lift": lift, "elbow_flex": elbow, "wrist_flex": -90.0 - lift - elbow}, "folding", least=4.0)
        self.bus.disable_torque(["shoulder_pan", "shoulder_lift", "elbow_flex"], num_retry=3); time.sleep(1.0)

    def close(self):
        self.bus.disconnect(disable_torque=False)


def describe(arm):
    raw = arm.raw(); d = to_deg(raw); (_, z, pitch), xyz, _ = fk(d[:5])
    print("joints (deg): " + "  ".join(f"{j} {v:+.1f}" for j, v in zip(ARM, d)) + f"  gripper raw {raw['gripper']}")
    print(f"fingers {pitch:+.1f} deg below level, roll {d[4] - ROLL_LEVEL:+.1f} deg from flat; temperatures {arm.temps()}")
    print("stiffness (P gain):", {j: int(v) for j, v in arm.bus.sync_read("P_Coefficient", normalize=False, num_retry=3).items()})
    print("holding:", {j: int(v) for j, v in arm.bus.sync_read('Torque_Enable', normalize=False, num_retry=3).items()})


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd not in ("status", "present", "grip", "level", "release", "rest", "park"):
        sys.exit(__doc__)
    if cmd != "status" and FLAG not in sys.argv:
        sys.exit(f"this moves the arm: add {FLAG} once Felix has said yes and the table is clear")
    if cmd in ("present", "park") and EMPTY not in sys.argv:
        sys.exit(f"{cmd} opens or squeezes the jaws: take out what they hold, then add {EMPTY}")
    arm = Arm()
    try:
        if cmd == "status":
            describe(arm); return
        arm.start()
        if cmd == "present":
            arm.level(); arm.jaws(OPEN); print("Jaws open. Put the handle in from the front, blade flat, then `rig.py grip`.")
        elif cmd == "grip":
            print("Jaws met the handle at raw", arm.grip()); describe(arm)
        elif cmd == "level":
            arm.level(); describe(arm)
        elif cmd == "release":
            arm.jaws(OPEN)
        elif cmd == "rest":
            arm.rest(); describe(arm)
        elif cmd == "park":
            arm.move(UNFOLD | {"shoulder_pan": 0.0}, "folding"); arm.P.park(Thrice(arm.bus), hold=False)
        print("temperatures:", arm.temps())
    except (RuntimeError, OSError, KeyboardInterrupt) as e:
        print(f"\n{e or 'interrupted'}\nThe arm is holding where it is."); sys.exit(1)
    finally:
        arm.close()


if __name__ == "__main__":
    main()
