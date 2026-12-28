# SO-101 balances a ping-pong ball on a paddle

The follower arm holds a paddle by its handle and tilts it with two wrist joints so that a ball stays on it.
The wrist camera sees the ball. It is fixed to the same hand as the paddle, so the paddle never moves in its picture.

**State (27 Dec 2026):** the real arm has kept one ball for 72 s, a flick with a finger included; 38 s was the longest stretch untouched. The pass mark is still open. History and failures: `NOTEBOOK.md`.

## At the table
You need a paddle, an **orange** ball (a white one looks like the glare on this table) and something to brace the handle with. **Red side up.**

1. Table clear: nothing within 45 cm in front of the arm's base or under the paddle, no other program using the arm. No bright lamp on the paddle: it burns the red out.
2. `source ~/so101/config.sh`, then in this folder:

```
$PY rig.py present --i-may-move-the-arm --jaws-are-empty     # goes to the balancing pose and opens the jaws
$PY rig.py grip --i-may-move-the-arm            # with the handle held in place: closes on it. Then brace it
$PY feel.py --i-may-move-the-arm --minutes 2    # unfolds, looks at the empty paddle, says when to put the ball on, balances
$PY rig.py status                               # joints and temperatures
$PY rig.py rest --i-may-move-the-arm            # folds the arm, paddle stays in the jaws
$PY rig.py release --i-may-move-the-arm         # hold the paddle first!
```

`feel.py` needs no calibration run: the paddle's red outline says where it lies in the jaws, the depth camera on the tripod how it leans, and it goes on learning the lean from every roll.
Lower the ball onto the middle, let it rest a moment, let go. Ctrl-C at any time: the paddle goes level and the arm holds.
Fold the arm between rounds: holding the paddle heats the elbow, and nothing watches it after a command has ended.

**Pass mark, set before the first try:** 60 s without a drop in 3 of 5 tries.

## Files
- `control.py`: where the ball is now (camera late by a known time, joint readings since then), and which tilt to ask for
- `sim.py`: pretend arms to tune and test that; `gains.json` holds the result
- `see.py`: finds the ball, turns pixels into cm on the paddle, calibrates from the rolled ball
- `rig.py`, `kin.py`: slow moves, gripping, arm geometry (from the Geometry Dash project)
- `feel.py`: the balancing program; `shape.json` holds the paddle's size and the lens
- `depth.py`: reads the Orbbec Astra depth camera on a Mac and measures how the paddle leans
- `balance.py`: the pretend arm, and the older, step by step way (`measure`, `calibrate`, `tilt`, `go`)
- `bounce_sim.py`: a study of bouncing the ball, simulation only
- `check.py`: the whole chain without the arm, and faults that must be caught
