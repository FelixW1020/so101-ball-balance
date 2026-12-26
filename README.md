# SO-101 balances a ping-pong ball on a paddle

The follower arm holds a paddle by its handle and tilts it with two wrist joints so that a ball stays on it.
The wrist camera sees the ball. It is fixed to the same hand as the paddle, so the paddle never moves in its picture.

**State (26 Dec 2026):** works on a pretend arm. Nothing has run on the real arm yet. History and failures: `NOTEBOOK.md`.

## At the table
You need a paddle, an **orange** ball (a white one looks like the glare on this table) and tape. Black side of the paddle up.

1. Table clear: pencil out of the jaws, iPad and boxes away, no other program using the arm. Nothing within 45 cm in front of the arm's base, or under the paddle.
2. `source ~/so101/config.sh`, then in this folder:

```
$PY rig.py present --i-may-move-the-arm --jaws-are-empty     # goes to the balancing pose and opens the jaws
$PY rig.py grip --i-may-move-the-arm            # with the handle held in place: closes on it. Then tape it
$PY see.py look                                 # one picture: is the ball found?
$PY balance.py measure --i-may-move-the-arm     # no ball, 20 s of small wiggles: camera delay, friction
$PY balance.py calibrate --i-may-move-the-arm   # roll the ball over the paddle and round its rim, 20 s
$PY balance.py tilt --i-may-move-the-arm        # ball in the middle at each beep, three times: how level? does it roll the way it should?
$PY balance.py go --i-may-move-the-arm --seconds 10
$PY rig.py release --i-may-move-the-arm         # hold the paddle first!
$PY rig.py park --i-may-move-the-arm --jaws-are-empty
```

Park the arm between sessions: holding the paddle heats the motors, and nothing watches them after a command has ended.
Calibrate again whenever the paddle has moved in the jaws. Ctrl-C at any time: the paddle goes level and the arm holds.

**Pass mark, set before the first try:** 60 s without a drop in 3 of 5 tries.

## Files
- `control.py`: where the ball is now (camera late by a known time, joint readings since then), and which tilt to ask for
- `sim.py`: pretend arms to tune and test that; `gains.json` holds the result
- `see.py`: finds the ball, turns pixels into cm on the paddle, calibrates from the rolled ball
- `rig.py`, `kin.py`: slow moves, gripping, arm geometry (from the Geometry Dash project)
- `balance.py`: the commands above
- `check.py`: the whole chain without the arm, and faults that must be caught
