# SO-101 bounces a ping-pong ball

![The arm bounces an orange ball on a red paddle](docs/bounce.gif)

An [SO-101](https://github.com/TheRobotStudio/SO-ARM100) robot arm bounced a ping-pong ball on a paddle 212 times in a row. It also balances a ball and rolls it along figures.

It uses a camera on its wrist, two wrist motors and a program in Python and C. There is no trained model and no GPU.

## Results

### Bouncing

| Round | Balls dropped | Made 10 in a row | Longest row |
|---|---|---|---|
| Night of 27 Dec 2026, 3 rounds | 21 | 0 | 8 |
| 28 Dec, 12:03 | 6 | 4 | 24 |
| 13:37 | 14 | 3 | 27 |
| 14:46 | 13 | 2 | 30 |
| 15:14 | 11 | 5 | 34 |
| 17:43 | 12 | 1 | 26 |
| 20:04 | 6 | 3 | **212** |

The program counts the hits. For the record, the phone that filmed it recorded 212 knocks, and each one matches a counted hit to within 30 ms. The row lasted 46 seconds.

It is not reliable yet. Over the six rounds from 12:03 to 20:04, 18 of 62 balls made 10 in a row. In the record round the other five balls made 21, 7, 4, 18 and 2.

### Balancing and rolling

![A finger flicks the ball and the arm brings it back](docs/flick.gif)

The arm kept one ball on the paddle for 72 seconds, including a flick with a finger. The first tries that evening lasted 0.6 seconds at most. While rolling a ball in circles and figures of eight, it kept the ball up for 58 seconds, 1 to 3 cm off the line.

The goal set before the first try is still open: 60 seconds without a drop in 3 of 5 tries.

## How it works

1. **See.** The wrist camera takes 30 pictures a second. The ball's position in the picture gives its direction, and its size gives its distance. The shutter is open for only 4 ms, so a falling ball doesn't blur into a streak.
2. **Predict.** A filter tracks the ball's position, speed and spin and works out where and when it will land. Pictures arrive about 50 ms late, and the filter allows for that.
3. **Swing.** There is some play behind the wrist motor that no sensor reports, so a stroke from standstill comes too late. The paddle never stops swinging, and each hit is timed to the swing.
4. **Steer.** At each hit the paddle tilts by a few degrees to send the ball back to the middle. The next three hits are planned again 100 times a second.

Balancing uses the same camera and filter, with a spring and a damper that decide the tilt.

## What made the difference

At 17:43 only 1 of 12 balls made 10 in a row. At 20:04 one made 212. To see which change mattered, each one was undone separately in simulation, with 320 balls per row:

| Version | Balls that made 10 in a row |
|---|---|
| 20:04 | 49 % |
| 20:04 without the tilt correction | 34 % |
| 20:04 with the old, gentler steering | 43 % |
| 20:04 with the old, higher bounces | 43 % |
| 17:43 | 37 % |

Each figure is good to about 3 points.

**The tilt correction** came from a second camera in the room. Tilting the paddle sends the ball only about half as far as the program assumed. With the correction, the program predicts the ball's sideways position after a hit to about 0.4 cm. Without it, the error is about 0.7 cm. Why the tilt works only half is still unknown.

**Stronger steering** helps only together with that correction.

**Letting go low** helps too. The camera could measure the height of 35 drops. Of the balls let go 11 cm or less above the paddle, 10 of 24 made 10 in a row. From higher up it was 1 of 11.

Three earlier mistakes cost the most time:

- The camera's lens value was 1.5 times too long, so the arm pushed too hard forward and back. The ball's own motion gave it away.
- A ball still held above the paddle was mistaken for one rolling on it.
- The simulated arm didn't overshoot like the real one, so tests passed while the real arm threw the ball.

[`NOTEBOOK.md`](NOTEBOOK.md) has every attempt, including the ones that failed.

## Try it without an arm

The simulators and self-tests need Python 3.12, NumPy, SciPy, OpenCV and a C compiler (`clang`).

```
python try_rhythm.py beat 100 case=weak    # bounces 100 simulated balls, with the weak tilt measured on the real arm
python juggle.py test                      # the bouncing program on a simulated arm
python sim.py test                         # balancing on 400 simulated arms
python see.py test                         # the ball finder on drawn pictures
```

## Run it on an arm

This code was written for one arm on one table. To use it on yours, expect to measure your own camera, paddle and joints.

You need:

- an SO-101 follower arm with a wrist camera, and LeRobot with the arm calibrated
- a paddle, red side up, with its handle taped firmly into the gripper
- an orange ball, because a white one looks like glare on the table
- an Orbbec Astra Pro depth camera on a tripod, which measures how the paddle leans and records the sound
- a Mac, because the ticks and the sound recording use macOS
- a replacement for `so101_core`, which connects to the motors and folds the arm. It is not in this repository, and `rig.py` imports it

**Keep the table clear** for 45 cm in front of the arm and under the paddle. Keep your hands away when the arm unfolds. Every command that moves the arm needs `--i-may-move-the-arm`.

`config.sh` sets `$PY` (Python) and `$FOLLOWER_PORT` (the arm's USB port).

```
source ~/so101/config.sh

# put the paddle in
$PY rig.py present --i-may-move-the-arm --jaws-are-empty    # unfolds and opens the jaws
$PY rig.py grip --i-may-move-the-arm                        # closes on the handle, then tape it

# balance
$PY feel.py --i-may-move-the-arm --minutes 2                # says when to put the ball on
$PY feel.py --i-may-move-the-arm --show                     # also rolls it along figures

# bounce
$PY juggle.py air --way beat --seconds 25 --stiff 64 --i-may-move-the-arm    # without a ball first
$PY juggle.py expose --i-may-move-the-arm                                    # hold the ball still for 15 s, sets the shutter
$PY juggle.py go --way beat --stiff 64 --i-may-move-the-arm                  # with a ball

# afterwards
$PY rig.py status                                           # joint angles and temperatures
$PY rig.py rest --i-may-move-the-arm                        # folds the arm, the paddle stays in
$PY rig.py release --i-may-move-the-arm                     # opens the jaws, so hold the paddle first
```

`--stiff 64` makes the wrist motor twice as stiff during the round and sets it back to 32 afterwards.

Press Ctrl-C at any time and the arm holds where it is. It also stops when a motor gets too hot, the wrist doesn't follow or something pushes the arm. Fold the arm between rounds, because holding the paddle heats the elbow motor and nothing watches it once a command has ended.

![How to let go of the ball for bouncing](docs/let_go_low_1228.png)

## Files

**Bouncing**

- `juggle.py`: runs it on the arm, step by step
- `bounce.py`: tracks the ball and decides each hit, on the real arm and in simulation
- `rhythm.py`, `rhythm.c`: plan the next three hits with the swing. `rhythm.json` has the settings
- `beat.py`: the ticks that say when to let go
- `hand.py`, `sway.py`: read from the wrist camera's film how the paddle really moved
- `exposure.py`, `exposure.c`: set the camera's shutter over USB
- `drops.py`, `surface.py`: measure how bouncy the paddle or another surface is, by sound
- `wrist_model.py`, `swing.py`: how the wrist motors follow their commands

**Balancing**

- `feel.py`: balances the ball. `shape.json` has the paddle's size and the lens
- `show.py`: the figures it rolls
- `control.py`: turns the ball's position into a tilt
- `balance.py`: an older, step-by-step version, and the loop with the safety stops

**Seeing and moving**

- `see.py`: finds the ball and turns pixels into centimetres on the paddle
- `depth.py`: reads the Orbbec depth camera on a Mac
- `rig.py`, `kin.py`: slow moves, gripping and arm geometry

**Simulation and tests**

- `sim.py`: simulated arms for balancing. `gains.json` has the result
- `try_bounce.py`, `try_rhythm.py`, `tune_rhythm.py`, `tune_rhythm.c`: simulated bouncing, and the search for settings
- `check.py`: runs everything without the arm, including faults it must catch

`arm.json`, `paddle.json`, `finder.json`, `exposure.json` and `hand.json` hold values measured on this arm.

**Earlier tries, kept for the notebook:** `ahead.py`, `ahead.c`, `bounce_sim.py`, `try_phases.py`, `lift.py`
