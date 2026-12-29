# SO-101 balances and bounces a ping-pong ball on a paddle

![A finger flicks the ball; the arm brings it back](docs/flick.gif)

The follower arm of an [SO-101](https://github.com/TheRobotStudio/SO-ARM100) holds a paddle by its handle and tilts it with two wrist joints so that a ball stays on it.
The wrist camera sees the ball. No training and no GPU: a filter works out where the ball is and how the paddle leans, a spring and a damper decide the tilt, 100 times a second.

## Where it stands (28 Dec 2026)

**Bouncing: 34 in a row on the real arm** (28 Dec, 15:14; 35 touches in the wrist camera's film). That round, eleven dropped balls: 2, 11, 34, 14, 1, 3, 1, 4, 2, 12 and 27 hits. Not yet reliable: over all five rounds of that day 15 of 56 balls made 10 or more, in the last one (17:43) 1 of 12. Why, and what was changed since, is in the [notebook](NOTEBOOK.md); the change has not been on the arm yet. The best on the evening before was 8.
So about one ball in four gets past 10.

**Balancing**

| Round, same evening | Longest time on the paddle |
|---|---|
| 18:28 first try by feel, about 35 balls | 0.6 s |
| 18:57 the wrist threw the ball | about 0.5 s (median) |
| 19:25 small, calm tilts | 8.2 s |
| 20:03 right lens number for the camera | **72 s with one ball**, a flick with a finger included (38 s untouched before it, 33 s after) |

- **The pass mark is still open:** 60 s without a drop in 3 of 5 tries, set before the first try.
- **In progress:** rolling the ball along figures (`feel.py --show`: circle, eight, four corners). First round on the real arm: up to 58 s with one ball, circles and eights recognisable but rough, 1 to 3 cm off.
- **What made the bouncing work:** the hand hangs on a hidden play behind the wrist that no encoder sees, so a stroke from rest is always late. Now the paddle keeps swinging in that play's own rhythm, 3.9 times a second, and the ball lands in step with it. The hand's movement is read from the wrist camera's film.

What went wrong on the way, and how it was found: [`NOTEBOOK.md`](NOTEBOOK.md). The three that mattered most:
1. The camera's lens number was 1.5 times too long, so the arm pushed too hard forward and back. Found from the ball's own motion, confirmed with a second camera.
2. A ball still in the hand, above the paddle, was taken for one rolling on it.
3. The pretend arm did not overshoot like the real one, so the tests passed while the real arm threw the ball.

## At the table
You need a paddle, an **orange** ball (a white one looks like the glare on this table) and something to brace the handle with. **Red side up.**

1. Table clear: nothing within 45 cm in front of the arm's base or under the paddle, no other program using the arm. No bright lamp on the paddle: it burns the red out.
2. `source ~/so101/config.sh`, then in this folder:

```
$PY rig.py present --i-may-move-the-arm --jaws-are-empty     # goes to the balancing pose and opens the jaws
$PY rig.py grip --i-may-move-the-arm            # with the handle held in place: closes on it. Then brace it
$PY feel.py --i-may-move-the-arm --minutes 2    # unfolds, looks at the empty paddle, says when to put the ball on, balances
$PY feel.py --i-may-move-the-arm --show         # in progress: rolls the ball along figures once it has lain steady for 6 s
$PY juggle.py air --way beat --seconds 25 --stiff 64 --i-may-move-the-arm    # bouncing, first without a ball: does the hand move as believed? Reads it from the film
$PY juggle.py expose --i-may-move-the-arm     # hold the ball still above the paddle for 15 s: how short may the camera's shutter be? `go` uses what it chose
$PY juggle.py go --way beat --stiff 64 --i-may-move-the-arm     # then with it: wait for the bell, let go 9 cm up on a high tick
$PY rig.py status                               # joints and temperatures
$PY rig.py rest --i-may-move-the-arm            # folds the arm, paddle stays in the jaws
$PY rig.py release --i-may-move-the-arm         # hold the paddle first!
```

`feel.py` needs no calibration run: the paddle's red outline says where it lies in the jaws, the depth camera on the tripod how it leans, and it goes on learning the lean from every roll.
Lower the ball onto the middle, let it rest a moment, let go. Ctrl-C at any time: the paddle goes level and the arm holds.
Fold the arm between rounds: holding the paddle heats the elbow, and nothing watches it after a command has ended.

![How to let go of the ball for bouncing](docs/let_go_1228.png)

## Files
- `control.py`: where the ball is now (camera late by a known time, joint readings since then), and which tilt to ask for
- `sim.py`: pretend arms to tune and test that; `gains.json` holds the result
- `see.py`: finds the ball, turns pixels into cm on the paddle, calibrates from the rolled ball
- `rig.py`, `kin.py`: slow moves, gripping, arm geometry (from the Geometry Dash project)
- `feel.py`: the balancing program; `shape.json` holds the paddle's size and the lens
- `show.py`: the figures
- `depth.py`: reads the Orbbec Astra depth camera on a Mac and measures how the paddle leans
- `balance.py`: the pretend arm, and the older, step by step way (`measure`, `calibrate`, `tilt`, `go`)
- `juggle.py`: bouncing on the real arm, step by step: strokes without a ball, a made-up ball, tilt only, one stroke, until it falls. `--way beat`, `still` or `swing`: the three ways of `rhythm.py` to begin
- `rhythm.py`, `rhythm.c`: the paddle keeps swinging and the ball lands in step with it. Every tick the next three hits are planned together, with the motor's own path and the hidden play behind the wrist in the plan. About 8 of 10 balls make 10 in a row in simulation; on the arm 3 to 4 of the first 6
- `beat.py`: ticks that say when to let go of the ball. `hand.py`: reads from the wrist camera's film whether the hand moves as believed
- `try_rhythm.py`, `try_bounce.py`: how many of a few hundred balls make 10 in a row on the pretend arm, with one thing worse than expected at a time; finds the settings (`rhythm.json`)
- `drops.py`: first step towards bouncing: drop the ball on the still paddle, measures how bouncy it is (sound) and how well the camera follows it
- `exposure.py`: sets the wrist camera's shutter over USB, so that a falling ball is a ball and not a streak
- `bounce.py`: decides the strokes for bouncing (one class, for the real arm and the pretend one). `try_phases.py`, `ahead.py`: earlier tries
- `bounce_sim.py`: a study of bouncing the ball, simulation only
- `check.py`: the whole chain without the arm, and faults that must be caught
