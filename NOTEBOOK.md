# Notebook: ball on a paddle

Everything tried, including what failed, and what replaced it.

## Where things stand (26 Dec 2026)
- The whole chain works on a pretend arm: pictures, ball finder, controller, sticking wrist, rolling ball.
- **Nothing has run on the real arm.** Next: the steps "At the table" in README.md. Moving the arm needs Felix's yes.
- Pass mark, set beforehand: 60 s without a drop in 3 of 5 tries.

## 26 Dec 2026

**Design.** Wrist roll tilts the paddle sideways, wrist flex forward and back; by the arm's model 1 deg of joint is 1 deg of tilt.
The wrist camera turns with the paddle, so the ball's place in the picture is its place on the paddle. No training: a filter that
allows for the camera's delay, a spring and a damper, and a push past the joints' friction.

**Simulator** (`sim.py`). Friction and lag start from the drawing project's measured joints (wrist flex: 0.30 deg, 39 ms). The wrist roll was
never measured, nor any joint with a paddle's weight, so every pretend arm draws its numbers from wide ranges.
- The first, untuned gains kept every ball for 15 s. Too good to believe, so it was made to fail on purpose: without control 90 % fall
  (half within 1.3 s); wrong sign or swapped axes: all fall; no push past friction: 11 % fall. Free rolling agrees with the formula within 1 %.
- Tuned gains, 400 pretend arms, 60 s each: none dropped, 0.14 cm from the middle (median). With a push every 10 s: none dropped.
  Circle of 3 cm in 6 s: none dropped, 0.83 cm off the circle.
- What hurts: a camera delay the controller does not know. Fine up to 0.20 s; at 0.25 s only 13 % are kept, but all are when it knows.
  So the delay is measured on the arm before anything else.
- These are results of a simulator. It has no paddle that slips in the jaws, no glare, no finger that pushes the ball on release.

**Ball finder** (`see.py`).
- First version found the ball in 5 % of the drawn pictures: my drawn table had the ball's colour by the limits I had guessed. Measured on a
  real wrist picture: the wood reaches saturation 126 at most, so the limit is now 150. Then 100 % found, 0.3 ms a picture.
- 13 % of that real picture would count as "white": use an orange ball.
- Calibration from the ball alone: its size (40 mm) gives the distance, rolling it round the rim gives middle and lens. On drawn pictures the
  ball is then placed within 0.1 cm at worst.

**The loop** (`balance.py`, `check.py`).
- `check.py` first hung for ever: the tick counter rounded down and never moved on when the clock stood a hair before the tick. Fixed.
- `go` made a new controller at the moment of letting go and so forgot how far the wrist hangs under the paddle. The paddle would have jerked.
  Now the same controller goes on. The pretend arm had passed with the fault too.
- On the pretend arm: delay found as 0.117 s (true 0.118), friction within 0.02 deg, 8 of 8 balls kept for 20 s. An arm that tilts the
  wrong way, a dropped ball and a blocked wrist are all noticed.

## Not yet verified
- Everything on the real arm: delay, friction of the wrist roll, whether the jaws hold a paddle, heat, the sign of the roll.
- Real pictures of a real ball on a real paddle.
