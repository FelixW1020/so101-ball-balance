# Notebook: ball on a paddle

Everything tried, including what failed, and what replaced it.

## Where things stand (26 Dec 2026)
- The whole chain works on a pretend arm: pictures, ball finder, controller, sticking wrist, rolling ball.
- On the real arm the wiggle test and the ball finder work. **`feel.py` balanced the ball for up to 8.2 s on 27 Dec 2026**; the pass mark (60 s, 3 of 5) is still open. The paddle needs a brace.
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

**Review of the arm code by a separate agent, before the arm moves.** It read everything and tried the arm's code on made-up motors. Eight faults, all
that my own check had missed; all fixed, and its made-up motors are now `check.py bus`:
- One wrong position reading, copied into the goals by a "blocked" stop, would have thrown the elbow (165 deg in its test). The drawing project
  had solved this already and I had copied the older code. Now a reading that does not fit is believed only as the middle of three.
- The paddle's weight probably makes the arm hang by 5 to 14 deg (its estimate). From about 9 deg on, my "wrist does not follow" stop would have ended every run.
  Now the wrist is raised until the fingers read level, before anything starts. With 11 deg of sag on the made-up motors: level within 0.1 deg.
- A "blocked" stop loosened the jaws. They keep their squeeze now.
- Nothing watches the heat between commands. No start above 55 C now, temperatures are printed after every command, and the arm must be parked between sessions.
- `park` and `present` would have worked the jaws on a held paddle: both now want `--jaws-are-empty`.
- "The arm was pushed" on a single reading (now 0.2 s in a row); a goal jump between the halves of the tilt test (now one loop);
  a wrong message when the start fails.

**The tilt test was wrong too,** found while testing those fixes. With a paddle leaning 1 deg or more the ball rolled away before the test tilt had done
anything: it refused a good arm ("1 deg acts like 2.66"). Now the ball is put down three times. The first time the paddle only holds still and the lean is
worked out from how the ball rolls off. Leans of 0 to 2.5 deg are found to about 0.2 deg.

**Read from the real arm, nothing moved (26 Dec, about 17:00):** stiffness 32 on base, shoulder, elbow and wrist flex, 16 on wrist roll and jaws; 31 to 35 C, jaws 45 C.
In the simulator the ball is kept at either stiffness (0.1 to 0.4 cm from the middle).

## 27 Dec 2026, first time on the real arm

- **Grip.** The first grip had the camera at the side: it saw only the paddle's edge. Now the camera is on top and the jaws hold the two narrow edges of the handle, red side up.
- **Wiggle test.** Camera 46 ms late (assumed 110). Friction 0.62 deg (wrist flex) and 0.43 deg (roll), more than the 0.30 assumed. The room in the film moves the right way for both joints, so the signs are right.
- **Ball finder.** The first limits did not find the real ball at all: under the ring light it is pale and its top burnt out white. Then bare wood counted as a ball in 211 of 629
  pictures of the empty paddle; now 0. In the shadow of a hand the ball was lost (153 of 551 pictures); now 447. It had also become so slow that the camera ran at half speed; now about 3 ms a picture.
- **Calibration by rolling the ball gave a paddle 35 cm long**: the ball had stayed on the far half and a finger lifted it at times. Replaced by a fit of the red rubber's outline and the ball together;
  the outline alone, from one picture, now says where the paddle lies (`balance.py look`).
- **Tilt test.** Round 1: the paddle leans 0.4 deg forward and 2.2 deg to the arm's left. Rounds 2 and 3 were not done: the ball rolled off before the program had taken it as resting.
- **First two balancing tries: the program said 6.4 s and 3.6 s. Both are void.** The film shows a finger on the ball the whole time. The voice had talked over the "let go" sound. The controller meanwhile
  learned a false lean from the held ball, and the ball shot off when it was let go. Now there is no cue: the arm waits until the camera no longer sees a hand, and only brakes the ball until then.
- **The paddle drooped in the grip,** about 5 deg in all, a little with every press of a finger: jaws on the two edges of the handle are a hinge. It needs a brace.

- **`feel.py`, at Felix's wish: just balance by feel,** without a pass mark or a calibration run. One rule: tilt against where the ball is and how fast it rolls; a ball that keeps drifting changes the idea of level.
  On the pretend arm with this arm's friction it kept the ball in all 5 runs of 40 s (first guess of the lean 1 to 2 deg wrong) and went on after the ball was knocked off and put back. Not tried on the real arm.
- **Rest with the paddle in** (`rig.py rest`): the elbow had reached 51 C from holding level. The old way of unfolding would have brought the paddle's far end to 5 cm above the table (worked out on paper, not run);
  now the arm stands up first, as it came down.

## 27 Dec 2026, evening: `feel.py` on the real arm

- **Too much light.** A white lamp at the tripod burnt the red out to white (saturation 6 instead of 130); the paddle's edge was then taken for a ball. The script now says so, waits, and sees no ball while it sees no red.
- **First round, 3 minutes, about 35 balls put on: it did not hold one.** One stayed 0.6 s. Felix saw it at once: "it's not level". The ball rolled to the arm's left every time.
  Two faults, both mine: the lean came from one photo that hung on a single roll of the night before and was about 4 deg wrong to the left; and the arm only braked while a hand was in the picture (64 % of the pictures with a ball), so it
  started to steer when the ball was gone. My tests had the hand gone after 0.4 s and the lean at most 2 deg wrong.
- **From the 14 clean rolls at the end:** the paddle leans +4.4 deg forward and 3.3 to 4.7 deg to the arm's left against the fingers. Now: steering from the first picture on, learning from every roll. Pretend arm with
  the hand lingering 1 s and the lean 4.5 deg wrong: the old version dropped 24 balls in 4 runs of 16 s, the new one none.
- **The paddle drooped about 2.5 deg more during the round** (photos before and after). It needs a brace.
- **Depth camera** (Felix's idea). The Astra on the tripod also measures distance; Orbbec's own driver does not support it on a Mac, `depth.py` speaks to it directly. Paddle against table: 7.9 deg forward, 4.4 deg left, the same to 0.2 deg from
  6 pictures to the next. Sideways that fits the rolls. Forward it says about 5 deg more than the rolls do; the film from the tripod sides with the rolls. Not explained: the camera looks 51 deg off straight down, or the table is not level.
  Not used for steering until that is known. *(Solved the same evening, see the next section: the depth camera was right.)*

![Where the ball went: over the arm's left edge](docs/falls_1227.png)
![The depth picture](docs/depth_1227.png)

## 27 Dec 2026, 18:57: second round of `feel.py`, the arm bounced

- **What happened:** the wrist swung between -19 and +14 deg and threw the ball. 27 times on the paddle, half a second each. Felix: "i don't need you to bounce the arm, i need you to just balance the ball from rolling around".
- **Two helpers looked for the cause,** one at the film, one at the joints. What they found, checked again by me where it says so:
  1. *The ball was seen in the wrong place.* 47 of 48 pictures looked at show the right thing circled, but about 3 cm too near the hand. The paddle in the model was 8 % too small: 13.3 cm wide; the depth camera says 14.3 (checked).
  2. *A ball still in the hand, over the paddle, was taken for one lying on it.* Lowering it looked like a fast roll, and the arm threw itself against it (checked in the pictures at 15.1 s). About 12 % of the reports.
  3. *The wrist overshoots.* It behaves like a spring (17 rad/s, damping 0.47), not like the slow joint in the pretend arm, which swung 3 deg where the real one swung 33. With the fitted joint it swings 34 (`balance.SPRUNG`).
- **I was wrong about the depth camera** (above: "5 deg too much forward"). With the right paddle size the rolls say 8.7 to 9.6 deg forward and 4.6 to 5.7 to the left; the depth camera had said 9.8 and 5.4. The paddle droops by about 10 deg in the jaws.
- **Now:** the right size; a ball counts only once it lies on the red (under 0.6 cm, 3 pictures); small slow pushes, 2 deg at most while a hand is in the picture; the depth camera measures the lean before every round.
  Pretend arm that overshoots, ball carried in by hand, lean guessed 3 deg wrong: swing 4.3 deg and no fall in 12, the old steering 14.3 deg and 3 falls in 15. With the lean 4.5 deg wrong the first ball falls and the second stays.

![The ball in the hand, taken for a ball on the paddle](docs/in_the_hand_1227.jpg)

## 27 Dec 2026, 19:25: third round, **the first real balance**

- **17 times put on, 1.5 to 8.2 s each with no hand in the picture**; the longest checked in both films (`runs/1227_192510_feel/first_balance.mp4`, on the Mac only). The round before: half a second each.
- **Every ball left over the far edge.** The lean it had learned stood at its limit of 12 deg forward, and that is what the depth camera measured just after the round: 12.0 forward, 5.1 to the left. No room was left to correct.
  The paddle had drooped another 2 deg in the jaws since the round before.
- **The depth camera failed at the start of the round:** it took the cardboard wall behind the arm, flat and bigger, for the paddle. Now only surfaces within 37 deg of the table's direction count. The round started from the photo's guess, 3 deg off.
- Wanted next, in Felix's order: first hold the ball steady, then bounce it.

![8 seconds, from the tripod](docs/first_balance_1227.jpg)

## 27 Dec 2026, 19:45: why every ball left over the far edge

- **The wrist camera's lens number was wrong: 315 px, it is about 205.** A helper found it: the ball seemed to answer forward tilt 1.9 times as strongly as side tilt, and lay "at 12 cm" where the rubber ends at 7.
- **Checked from the outside with the tripod film** (431 pictures, the paddle's own edges as the ruler, no hand in the picture). For 1 cm of real way forward the old number reported 1.29 to 1.45 cm, 205 reports 0.89 to 1.06; sideways 0.9 with either. So the arm pushed too hard forward and back, and swung.
  The size of the ball alone gives 225 to 250 px, so 205 may be a little low. The depth camera gives the blade: widest 7.5 cm from the far end, 14 cm across, rubber about 13 cm long.
- **The limit on the learned lean** (12 deg, exactly the paddle's droop) was the second cause. It is gone; the tilt spent on the ball itself stays limited to 6.5 deg.
- **Once the ball has settled (3 to 5 s) the steering gets softer:** quicker steering only answers the camera's noise.
- The helper wanted to allow 4 deg of push with a hand in the picture. That failed the calmness test (6.2 deg of swing, limit 6), so it stays at 2. Price: with a first guess 3 deg wrong the first ball falls, the second stays.
- **Pretend arm:** the ball stays a whole minute in 3 of 3 while the paddle droops 2 deg more; swing 1.2 to 1.9 deg after the first seconds. All 19 parts of `check.py` pass. **Not yet run on the real arm.**
- `paddle.json`, used by `balance.py go`, still has the old lens number.

![The tripod film as a ruler: rubber in blue, ball in green](docs/ruler_1227.jpg)

## 27 Dec 2026, 20:03: **72 seconds with one ball, and a flick caught**

- **One ball stayed 72 s** (5.2 to 77.3 s of the round). At 43.8 s Felix flicked it sideways with a finger; it rolled nearly 5 cm out and the arm brought it back. Without a hand: 37.9 s before, 33.3 s after. Checked in both films.
- The depth camera and the photo agreed at the start (9.5/5.5 and 9.4/6.6 deg), so the first ball stayed at once.
- **This is not the pass mark** (60 s in 3 of 5 tries, nobody touching it): one ball, one touch. The round was stopped after 105 s.
- **Why it left in the end:** the ball sticks to the rubber (41 s of the 72 it lay still while the wrist moved up to a degree), and the wrist's flex joint sticks as well (0.8 to 0.95 deg of push before it moves, the model had 0.5; it ran 1 to 2 deg behind its goal).
  While the ball lay still off the middle, the steering went on raising its idea of the lean (12.2 deg, the outline says about 11.1) until the ball broke loose too fast. Before that it wandered up to 4 cm to either side.
- **Next, Felix's wish: roll the ball along figures** (`show.py`: circle, lying eight, four corners). On the pretend arm the ball follows, but more than a second behind.

![Flicked at 43.8 s, back near the middle 4 s later](docs/flick_1227.jpg)

## 27 Dec 2026, 20:28: rolling the ball along figures (pretend arm only)

- **First try:** the ball followed the circle more than a second late, 2.8 cm behind the target, and three checks failed.
- **The pretend arm was too kind again.** Fitted to the 72 s round it now has more friction in the joints (the flex joint needs 0.83 deg of push before it moves), a ball that sticks to the rubber at rest, and a paddle that seems to lean more the further out the ball lies (0.17 deg per cm; a guess, the data only just show it).
- **What helped** (a helper's tuning, checked here with other seeds): once settled, steer firmly (spring 3.9 instead of 2.2) but learn the lean slowly (0.35 instead of 0.8); aim at where the target will be when the tilt takes effect; up to 10 deg of push instead of 6.5.
  What did not: more push against the joints' friction, and a filter that knows about the sticking.
- **Result:** circle and eight, corners and circle back: 1.1 cm from the target (median), 95 % under 1.8 cm, no falls. A minute in the middle: 3 of 3, swing under 1.7 deg.
- **Flicks:** the real one was 15 to 16 cm/s. With the ball in the middle, 15 to 18 cm/s is caught (6 of 6). **With the ball out on its circle, the same flick outward loses it, every time (5 of 5):** about 4 cm to stop, 4 cm of paddle left. My first version of this check flicked at 20 cm/s in mid-circle and failed; I moved the flick to the middle and keep the limit written down here.
- First run on the real arm: next section.

## 27 Dec 2026, 20:29: figures on the real arm, first round

- **Five balls in three minutes: 58, 41, 30, 9 and 17 s**, no hand in the picture; the last one was still on when the time was up. The other four rolled off, over four different edges, all of them while a figure was running.
- **The figures are rough.** The ball was 1.1 to 2.7 cm from where it should have been (median, by figure; pretend arm: 1.1). The first ball's circle looks more like a triangle and its eight is lopsided. The best are the third ball's circle (round, but smaller than asked) and its eight. The corners were reached twice of four before the ball fell. Nothing got as far as the circle the other way.
- The ball moves in jerks: it sticks, then runs. That is what the pretend arm still shows too little of.
- **The finder lost a ball that lay still in the middle** for 0.7 s at 77.2 s, with its dark print facing the camera. The program counted that as a fall and started again (it reported 6 and 34 s instead of 41).
- The paddle leaned 7.1 deg forward by the depth camera at the start; the arm had learned 9.7 to 11.7 later. Either it droops while it works or the start value was too low; not looked into.

![Asked for in grey, rolled in orange. Numbers: which ball](docs/figures_1227.png)

## 27 Dec 2026, evening: can it bounce the ball? (simulation only, nothing has moved)

Felix's order: hold the ball steady first, then bounce it. A helper studied the second part with a pretend arm (`bounce_sim.py`); I recomputed the paper numbers and reran the simulation with other random seeds.

- **Best height about 8 cm:** 255 ms in the air, 7 to 8 pictures per bounce, the wrist turning 36 deg/s at the hit, a swing of about 1.7 deg either way. At 2 cm friction swallows the stroke; the wrist camera sees the whole ball only up to about 7 cm.
- **Wrist flex alone is enough.** It must be level at the moment of the hit. Lifting with the elbow as well did no better.
- **Sideways drift adds up:** 1 deg of wrong tilt moves the next landing by 1.1 cm. Without steering the ball is gone after about 6 bounces.
- **Simulated, 8 cm:** helper, 60 s, 200 runs: 99 % still going. My rerun, 15 s, 60 runs: all still going; with every unknown made worse 65 %, the worst run 2 bounces.
  The controller in the simulation knows the simulator's physics, so this is an upper limit. The helper's guess for the real arm is 10 to 30 in a row after tuning.
- **Weakest point: the grip.** A paddle that gives by up to 6 deg per g loses a third of the runs within 10 s. It has to be braced first.
- **Must change first:** the ball finder's search box ends about 2.3 cm above the red, so it would lose a bouncing ball.
- **Tests in order (pass marks proposed, not agreed):** drop the ball on the still paddle and time the bounces by sound (bounciness 0.7 to 0.9) / ball held at 0 to 8 cm, found in 90 % of pictures / strokes without a ball / drops with tilting only / one hit of 8 +- 2 cm, 8 of 10 / three in a row, then ten.
- Sources: arXiv 2604.11349 (bounciness of ball and racket); Phys. Rev. E 63, 011902 (why hitting while the paddle slows down steadies the height).

## 27 Dec 2026, 20:42: towards bouncing, preparations (nothing moved)

- Felix's next step is bouncing the ball. The bouncing simulation still had the old lens number and too little friction in the wrist. With tonight's numbers: 98 to 100 % of 40 runs still going after 10 s, at 5, 8, 10 and 13 cm.
- **The ball finder only took a ball that touches the red.** It can now also look for a flying one (`air=True`): on two films every ball held over the paddle that was looked at was found, up to about 8 cm up; 3 false finds in about 880 pictures without a ball on the red, two of them skin.
- **Worry: smear.** Indoors the camera exposes so long that a fast ball is a streak. How much that hurts is not known yet.
- **`drops.py`, the first measurement:** paddle level and still, ball dropped five times. The sound gives the bounciness (each flight lasts e times the one before), the film gives how often a flying ball is found and whether it falls at 981 cm/s2, which tests the lens number. On made-up data it finds e = 0.80 and 984 cm/s2. Not yet run on the arm.
- I had taken "Realtek USB2.0 Audio" for the wrist camera's microphone. It is the audio jack of the dock; the wrist camera has none. Felix's doubt about the microphone found it before the test ran. Now: the depth camera's own microphones, on the tripod.

## 27 Dec 2026, 21:10: the bouncing controller, on the pretend arm only

- `bounce.py` decides 100 times a second where the two wrist joints go (0.08 ms a decision). 60 pretend drops of 15 s each: at 6 cm a median of 69 bounces in a row, 97 % still going at the end; with every unknown bad at once a median of 8, 23 % still going.
- What hurts most by itself: a paddle that gives in the grip. 3 deg per g: 90 % still going; 6 deg per g: 17 %. So the paddle has to be braced before the first strokes.
- Not solved: a hand waving the ball starts strokes in 20 % of tries; the paddle can overshoot its planned 28 cm/s to about 39; the change from bouncing to `feel.py`'s balancing is untested.
- Order for the real arm: drops on the still paddle (`drops.py`), strokes without a ball, tilting only, one stroke, three strokes.

## 27 Dec 2026, 21:21: the drop test on the real arm

- Paddle held level and still (lean 9.3 deg forward, 5.4 left by the depth camera), Felix dropped the ball, 8 good drops.
- **Bounciness 0.67** (0.64 to 0.71 in six clean rows), lower than the 0.75 to 0.85 the simulation assumed. The paddle was not braced: part of it may be the grip giving. To keep a ball at 6 cm the paddle now needs about 21 cm/s at the hit in place of 12.
- **The camera follows a flying ball.** Flights with a top up to 9 cm: found in 62 of 66 pictures in the 12 flights with enough pictures for a fit (a 13th, 0.13 s long, had too few); the fall comes out at 945 cm/s2 (981 is true), so lengths are right to about 4 %. Smear is no obstacle. Higher than 9 cm the ball leaves the picture, as computed.
- The program first said "0 drops": a bounce rings on for 0.2 s and the next ones are ten times quieter, so my knock finder threw them away; and the film was laid over the sound where the ball lay still, which fits any flight. Both mended in `drops.py`, the numbers above are from the mended one.
- With 0.65 to 0.72 the pretend arm still bounces, but less surely: 75 to 81 % going after 8 s at 4, 6 and 8 cm (16 drops each); what ends it is a ball that hops too low in the first hits.
- `juggle.py` connects the bouncing controller to the arm. Steps: swings without a ball, tilt only, one stroke, three, free. On its pretend arm all five pass.

## 27 Dec 2026, 21:28: twelve swings without a ball, on the real arm

- Asked 10, 15, 20, 25 cm/s of the paddle's middle at the moment of the hit; done 9, 14, 19, 25. Off level at that moment by 0.4 deg at most. The fastest point comes 11 to 27 ms before the end. No heat (elbow 34 to 35 C). The wrist is good enough for this.
- **The paddle nods in the grip:** in the wrist film it tips against the fingers by up to 1.0 deg at 10 cm/s, 1.4 at 20 and 1.7 at 25, forward and back, and comes back each time. No sign of a brace in this round: the lean was the same as before (9.3 and 5.4 deg).
- On the pretend arm with bounciness 0.65 to 0.72 and a grip that gives 1.4 to 2.7 deg per g: 25 % of 20 drops still going after 8 s, against 75 % with a grip that gives 0.5 to 1. The first hops get too low. So the grip decides whether this works.

## 27 Dec 2026, 21:35: a brace under the handle, the same twelve swings

- Felix taped a stiff strip flat under the handle and both jaws. The jaws hold the handle only from its two sides, so it could rock between them like a seesaw.
- The droop went from 9.3 to 6.5 deg forward (7.5 after the swings: it gave a little). The nod from peak to peak: 2.5 -> 1.5 deg at 20 cm/s, 3.1 -> 1.7 at 25. Speeds as asked again: 8, 13, 18, 26 cm/s for 10, 15, 20, 25.

## 27 Dec 2026, 21:39: the ball on the paddle, tilting only, and why it failed

- Four drops, no strokes. The program noticed all four, but counted only 6, 2, 2 and 2 hits. Part of that is the ball: at a bounciness of .67 a hop keeps 45 % of its height, so 8 cm is gone after about three hops even on a still paddle.
- The rest is the wrist. It turns 22 cm behind the paddle's middle, so tilting forward or back also lifts or lowers the paddle. At the second hit of balls 2 to 4 it was sinking at 24 to 31 cm/s and swallowed the hop; under ball 1 it rose at 30 cm/s and threw the ball forward. The wrist also ran about 4 deg past its goal.
- Cause: each motor draws its own path to a goal and never speeds up quicker than its setting `Acceleration`, 254 on all six (2232 deg/s2 on paper). With that in the model the roll joint's log fits to 0.14 deg, flex to 0.4 (swings) and 0.7 (tilting). The simulation had no such limit, so its "4 in 5" was wrong.
- Simulation with the limit (`try_bounce.py servo`): 0 of 24 tries still going after 8 s, also with higher drops, higher bounces and a controller that plans with the limit (tried, no help, taken out). Without the limit (`servofree`): 19 of 24. The setting 0 means no limit, says the maker's register table.
- `juggle.py ... --quick-wrist` sets the two wrist motors to 0 for a round and back to 254 at its end. Not tried on the arm yet.
- Wrong turn: one fit over two rounds gave flex numbers that fitted neither, and for a while it looked as if lifting the limit did not help.

## 27 Dec 2026, 21:46: the swings with the wrist's limit lifted

- `juggle.py swing --quick-wrist`, no ball: 9, 14, 20 and 25 cm/s for 10, 15, 20, 25 asked; nod 1.3 deg at 20 cm/s and 1.6 at 25; no heat; the setting went back to 254 by itself.
- It says nothing about the fix: the wrist followed its goals 85 ms late with and without the limit, because a smooth stroke stays under it (1,800 deg/s2 at most both times).
- `juggle.py flick` is made for that: quick 5 deg tilts without a ball, first with the limit, then without. Tried on the pretend arm only.

## 27 Dec 2026, 21:51: quick tilts: it is a delay, not the acceleration limit

- `juggle.py flick`, 5 deg tilts without a ball. Half way after 97 ms with the limit and 93 without (forward/back), 113 and 108 (sideways); 85 % after 183 and 172, 173 and 182. Lifting the limit does nothing: the explanation from 21:39 was wrong, and so was its "19 of 24".
- What the steps show: nothing for about 45 ms after a new goal, three quarters of the way within 120 ms, then it creeps. The pretend arms had 6 to 8 ms of delay. Replayed over all recorded rounds the new model is right for the sideways joint (off by 0.2 to 0.9 deg); forward/back lies somewhere between 30 ms (smooth swings) and 55 ms (quick corrections).
- So the controller now counts on 48 ms, and it no longer waits for a picture that proves the first bounce (`juggle.REAL`). Simulated, still going after 4 to 6 s: 81 % when it starts at once, 50 % when it waits; 71 to 93 % for delays of 20 to 45 ms, 43 to 57 % at 55 ms; 16 of 24 on new random tries. These numbers come from the same kind of simulation that was wrong twice tonight.
- The price: a ball waved about by hand sets off a stroke in 47 % of the tries (20 % before); the paddle gets no faster by it (39 cm/s at most). So: hold the ball still, let go, hand away.
- The pretend arm in `juggle.py test` has the measured wrist now. Its flick check failed at 220 ms against a bound of 200 that was made for the quick pretend wrist; the bound is 300 now.

## 27 Dec 2026, 21:58: one stroke for each ball, on the arm: it swings, but too late

- First round (21:56): 45 s and no ball dropped, the cue was probably not heard (Mac volume at 19 %). Second round: nine balls in 62 s, all nine noticed, a stroke started for eight; the ninth came down 9 cm off the middle and was rightly left alone.
- No stroke is confirmed at the right moment. In six the paddle was fastest 39 to 80 ms after the counted hit (at the hit: -5 to +17 cm/s, in four of them sinking); in two no upward stroke is to be seen in the log.
- Why: a stroke dips first and then goes up, so that the paddle is level at the hit. The real wrist turns round 60 to 80 ms after its goal does; the plan counted on 48 ms, and from the moment the ball is noticed to the hit there are only 70 to 200 ms.
- Tried in simulation with a delay of 60 ms, 16 tries each: as tonight 31 % still going after 4 s; dropped from 14 to 16 cm 44 %, from 22 to 25 cm 12 %; paddle waiting 2 to 5 deg dipped 50, 31, 19, 6 %; counting on 62 ms 44 %. None is clearly better than the others; the dip was taken out again.
- The simulation is still kinder than the arm (31 % against none of eight). Next: fit the forward/back joint to all of tonight's logs, check it on a round it has not seen, and only then change the controller. Worth a look too: lifting the paddle with the shoulder or elbow, which need not tilt it, and a stiffer wrist setting.
- Mended: a round stopped by hand lost its list of balls.

## 27 Dec 2026, 22:10: when did the balls of that round really land?

- The times above are the program's own predictions, so they were checked against the pictures: a free flight fitted to each hop of the first six balls (4 to 5 pictures a hop, 0.04 to 0.46 cm off). The second landing was 0 to 15 ms later than the program thought: its clock is good. The paddle was fastest 36 to 75 ms after the true landing for five balls, 145 ms for the sixth.
- A wrong turn: read off the film by eye the landings looked 20 to 60 ms later. One picture is 33 ms, that is too coarse.
- New: the hops are short, 150 to 190 ms (up at 72 to 87 cm/s, 2.7 to 3.9 cm high), and the ball wanders: at the second landing it was 2 to 4 cm nearer to the arm than the middle for five of six balls. A stroke on time would not be enough, the first hop has to go straighter too.

## 27 Dec 2026, 22:25: can shoulder and elbow lift the paddle? (worked out, not measured)

- Level, straight up: no. Two joints have to turn against each other, 4.3 to 5.6 deg per cm. At 20 to 25 cm/s that asks 1.2 to 1.4 times what the elbow's motor can give at most; about 12 to 16 cm/s is the limit.
- The elbow alone, with the paddle tilting a little: perhaps. It turns 35 cm behind the paddle's middle, so 1.6 deg of tilt per cm in place of the wrist's 2.6, at about 0.8 of the motor's strength.
- In a side-view simulation (400 drops a case) wrist only keeps 72 % going when the motors are 25 ms later than believed and 37 % at 35 ms; the elbow with the wrist steering 97 and 74 %. If the elbow is 1.5 times slower than the wrist it is worse than today: 50 %. The order counts, not the numbers: the same simulation gives today's way 94 to 99 % without surprises, and the arm did none of eight.
- `lift.py`: a test without a ball, two slow lifts and nine strokes, never more than 3 cm from level. All its checks on a pretend arm pass; not run on the arm. It has to show how late the elbow really is.

## 27 Dec 2026, 22:29: first try of lift.py on the arm: the elbow goes up but not down

- It stopped itself in the second slow lift, as it should. The elbow had gone up .8 deg at once; it did not come down with its goal 3.1 deg below it: the gears rub so much under the paddle's weight that they nearly hold it alone. The program allowed 2.5 deg of extra push.
- On the pretend arm the same stop, word for word, comes with .70 Nm of friction in the elbow and not with .55; .15 had been assumed. The program may now push 4.5 deg; the 3 cm limit is unchanged.

## 27 Dec 2026, 22:32: the elbow lifts, but no better than the wrist

- `lift.py go`, no ball, all eleven lifts done, no stop. Upward speed at the planned moment for 15, 20 and 25 cm/s asked: elbow alone 12, 19, 17 to 21; elbow and wrist together 13, 22, 19 to 20. The wrist alone had done 13 to 14, 18 to 20, 25 to 26 in tonight's two swing rounds with the brace.
- At 25 cm/s the elbow was fastest 28 ms and both together 73 ms after the planned moment, the wrist 4 to 17 ms before it. Friction from the slow lifts: elbow 2.0 deg of goal, wrist 1.0. The shoulder gave up to 1.0 deg. The elbow warmed from 39 to 43 C.
- So the elbow is dropped: weaker, stickier and later where it counts.
- What the comparison shows about the wrist: a stroke planned 220 ms ahead comes on time and at full speed. With the ball it had 70 to 200 ms. The wrist is good enough once the ball bounces in a rhythm it can plan for; the start is what fails.

## 27 Dec 2026, late: why the bouncing fails, now with a wrist that fails the same way

- **Correction to 21:51.** The motors' acceleration limit is real. `Acceleration` = 0 changed nothing because a second setting, `Maximum_Acceleration`, stands at 254 on all six motors (read from the arm, nothing written). 254 = 2232 deg/s2.
- `wrist_model.py` (fitted to eight rounds, checked on four others): 6 ms delay, that limit, a lag of 26 ms (flex) and 54 ms (roll), friction, and the arm giving way a little. On the two ball and tilt rounds it had not seen, the paddle's upward speed at the hits is 1.6 and 3.6 cm/s off, the older models 6 to 10.
- With this wrist in the simulation, the program of 21:58 keeps the ball going for 4 s in 4 % of the tries. With the older wrist it was 75 %: that is why it looked ready and was not.
- Bounciness depends on the speed: 40 landings on the still paddle give .69 at 110 cm/s and .76 at 80 cm/s.
- Drift of the first hop: the lean was learned anew from ball to ball and went up to 6 deg wrong. It now stays within 1 deg of what the depth camera measured and starts afresh with every ball.
- `swing.py` (option `servo` of the Bouncer, not yet used on the arm): tries 600 strokes on the wrist model at every tick, two hits ahead. First strokes come within .5 deg and 4 cm/s in the simulation. A round lasts 8 hits instead of 5, but none of 12 lasts 4 s.
- What would help, 12 tries each, share still going after 4 s: as it is 0 %; bounciness .76: 8 %, .81: 33 to 75 %, .86: 58 to 75 %; acceleration limit doubled 25 %, nearly gone 58 %; a stiffer wrist motor 17 %. Dropping from higher did not help.
- So: first a bouncier surface.

## 27 Dec 2026, 22:57: the strokes planned on the wrist model, on the arm

- `juggle.py air` (the arm moves, the ball is made up and bounces off the paddle as the encoders show it, bounciness .71): 8, 7, 6, 6, 6 hits. The pretend arm had said 7, 7, 6, 6. So the wrist model holds on the arm.
- `juggle.py go`, real ball, 45 s: six balls, all noticed, 4, 4, 5, 4, 4, 4 hits, none left sideways. A seventh had just landed when the time was up.
- Paddle's upward speed at the second landing: 8, 21, 7, 7, 10, 13 cm/s, all upwards. At 21:58 it was -5, -6, 16, -8, 6, -6, 0, 0. The program's estimate of the hop after it is higher than the hop before for five of the six balls (such as 2.9 to 3.6 cm); a still paddle would have halved it.
- What fails now is the third landing: the paddle is still on its way down (-10, -12, -18, -5, 5, 1 cm/s). With the made-up ball it was going up at 6 to 14 there.
- What is different with the real ball: the paddle gives back less (.64 to .68 as learned by the program, .71 to .76 with the made-up ball), and the ball lands further towards the arm each time (1.4, 1.9, 3.0 cm), which asks for more tilt.

## 27 Dec 2026, 23:03: how bouncy a hard surface is (surface.py, by ear)

- The bare table: the ball keeps 90 % of its speed after a hop of 38 cm and 93 to 94 % on low hops. Three long rows of 13, 20 and 10 flights, each a clean series (1.6 to 7.5 ms off one constant ratio). The paddle keeps 66 to 69 % at 110 cm/s.
- So it is the paddle that takes the energy, not the ball. The table is the best case: a thing held in the jaws gives way a little.
- A light thing lying on the table would sound like the table. It has to be held by its handle or edge for the test, as the arm would hold it.

## 27 Dec 2026, 23:13: looking ahead, in the simulation, with the paddle as it is

- Felix wants to keep his paddle, so the simulation now has its real bounciness (.66 at 100 cm/s, less for a faster ball). The program of 22:58 then makes 4 hits a ball in it, as on the arm.
- `ahead.c`, `ahead.py`: wrist and ball are worked out together, four hits ahead, about 500 goal sequences at each tick. The paddle may start back before the hit, and the ball is played 2.5 cm beyond the middle, where the same turn lifts more. 9 to 12 hits instead of 4.
- What the wrist can give against what the paddle needs, in steady rhythm with 4 cm hops: 1.1 as it is, 1.3 with the ball 4 cm out, 2.0 with the flex motor twice as stiff (P gain 64 instead of 32) as well. The model's lag is 26 ms at P 32 and 54 ms at P 16, so it should halve again.
- With twice the stiffness 20 to 40 % of the tries still go after 4 s, all disturbances included. Heights, weights and horizons make no clear difference beyond that (10 to 14 tries each).
- `juggle.py stiff` measures lag, friction and trembling at 32, 48 and 64 on the arm; `--stiff 64` plays with it and puts it back. Not yet run.

## 27 Dec 2026, 23:18: a stiffer wrist motor and looking ahead, on the arm

- `juggle.py stiff`: quick 3 and 5 deg tilts of flex are 85 % done after 148, 123 and 96 ms at P gain 32, 48 and 64; they swing past by 5, 9 and 10 %; at 32 they end up to 1.3 deg off, at 64 within .2 deg. No trembling. The wrist model with lag and friction divided by the stiffness fits to .24 to .34 deg. (The first try stopped itself: it took the way to level for trembling. It now goes there slowly before it looks.)
- `air --stiff 64`, made-up ball of bounciness .66: 31 hits. At 22:57 it was 6 to 8, with a livelier ball.
- `go --stiff 64`, real ball: 8, 6, 4, 5, 4, 8, 8, 8 hits (mean 6.4, before 4.2). Three balls ran off over the far edge.
- Not understood: several hits with the far edge 4 deg up sent the ball away from the arm at 40 cm/s; the program expects the opposite. First guess, the paddle nods in the grip when the wrist jerks harder: refuted by the film (.24 deg per 1000 deg/s2, 1 to 99 % of the pictures within -1.7 and +.3 deg).
- Also: the program learns a bounciness of .55 to .63 while playing, less than the .66 of a still paddle.

## 27 Dec 2026, 23:50: why the real ball does so much worse than the made-up one: the hand sways, and no encoder sees it

Worked out from the films and logs of the evening; the arm was folded.

- **What it is.** When the wrist jerks, the hand with paddle and camera gets only part of the jerk at once. The rest comes through something soft that swings 3 times a second and hardly dies out. The logged tilt is already the sum of
  shoulder, elbow and wrist, so what gives way has no encoder: plastic, a screw, the grip or the foot of the arm. `wrist_model.Hand`: 18.85 rad/s, damping .10, 80 % of the jerk (halves of the round: 67 and 81 %).
- **How it is known.**
  - The room in the wrist camera's film. In the same pictures roll is 48 ms late and pitch 84 ms: one camera cannot be late by two amounts. With the sway the match on pictures not used for the fit is .76 to .80, with the encoders alone .53 to .63.
  - The front camera, which has nothing to do with the wrist: the paddle's far edge follows the encoders with .56, with the sway .78.
  - The program's own tracking, played again on four recorded rounds: the height of the ball is predicted to .51 cm instead of .80, .45 instead of .61, .53 instead of .63; in the fourth, with the fewest pictures, .80 instead of .68. Only the first of them was used for the fit.
  - Without a ball (`stiff`) it is there too, at all three stiffnesses, best at 60 to 80 % (match .66 to .72, without it about .6).
  - With the sway put into the pretend arm it plays like the real one: 7.2 hits on average (real 6.4) with the stiffer motor, 6.2 (real 4.2) with the normal one. Without it: 13.
- **Where.** The ball's flights put the turning point 20 to 25 cm behind the paddle's middle (90 % range 5 to 25), near the wrist joint (22 cm). The foot of the arm would be much further away. Few flights (11), so a hint, not proof.
- **What it costs.** 40 simulated balls each, today's program: no sway 16.6 hits and 48 % still going after 4 s; share .1: 15.2 and 25 %; .2: 11.5 and 8 %; .4: 7.1 and 0 %; .8: 6.5 and 0 %.
- **Planning around it does not work (yet).** The tracking and the planner can take the sway into account (`sway=`), hit on the first landing (`early=1`), look 2 s ahead, and go for hops of 9.5 cm, where the beat comes close to the arm's own
  3 swings a second (reserve 2.4 instead of .5). With everything known this keeps about half the balls going for 4 s. With realistic errors: 6 to 7 hits, as before. So none of it is switched on.
- **New:** `sway.py runs/<round>` says how large the sway is (5 s). From now on a round also writes down every joint and when each picture came.
- **Wrong turns.** (1) A picture delay of 70 to 80 ms looked like the answer; it was the sway in disguise. (2) I took the lens for 7.5 px per degree; it is 3.6 in the middle. (3) I thought shoulder and elbow were read and thrown away; they
  are in the sum. (4) A first spring, fitted with the wrong scale, made the ball's flights no better, and a control beat it. (5) In the front film I took the wrist camera for the upper arm.

## 28 Dec 2026, 00:25: the wrist's screws tightened, and the sway is still there

- By hand, arm folded, wrist motor holding: the foot does not move, there is a little play at the wrist joint. Felix tightened the screws there.
- `stiff` again without a ball. The round now writes down every joint and the exact time of each picture, and with that the spring describes the room's movement almost completely: match .96 on the half not used for the fit, encoders alone .50.
- **Not better:** share .93, 3.8 swings a second, damping .07 (before, from the same test: share .91, 3.4 swings, lined up less exactly). A faster swing means the soft place got about a fifth stiffer, no more.
- A share close to 1 is what a hand does that hangs on a spring behind the last encoder; an arm that rocks as a whole should give less. So the soft place should lie between the wrist flex motor's shaft and the gripper. A thought, not a measurement.
  Shoulder and elbow moved by .4 and .7 deg, and that is in the encoders' sum already.
- Wrong turn: the first comparison lined the old and the new film up wrongly and showed no sway at all; the exact times put that right.

## 28 Dec 2026, 00:33: a phone film from the side shows where the arm gives

- `stiff` once more without a ball, filmed from the side by a phone in slow motion (120 pictures a second). The wrist camera says 91 % sway, 3.7 swings a second: the same as ten minutes before.
- The film agrees with the spring found by the wrist camera: the paddle's edge follows it with match .996, the encoders alone .928.
- About 760 points on arm, paddle and paper were followed through the stiffness 64 part, and each point's movement split into what the wrist's encoder says, what shoulder and elbow say, and the hidden sway.
- **About 60 % of the sway arises at the wrist joint, about 40 % before it.** For one degree of sway the hand turns .70 deg in the picture, the forearm .30 (90 % range .21 to .36). The two together would make the hand turn about x = 391 in the picture; measured 373 (366 to 380).
- Gripper, tape and paddle turn as one piece. **So the idea of 00:25 (soft place between the wrist motor's shaft and the gripper) was wrong as far as the second motor and the gripper go.**
- Open: whether the 40 % come from the elbow, the forearm itself or lower down. The elbow was outside the picture.
- Wrong turn: turning angles of small patches alone were too shaky (the forearm's two patches said .19 and .34).

## 28 Dec 2026, 00:43: another ball round, no better

- `go --stiff 64`, stopped by Felix after about half a minute (the stop worked: arm held, stiffness back at 32). Six balls: **8, 3, 5, 5, 4, 2 hits, mean 4.5** (23:18, same settings: mean 6.4 over eight balls). Too few balls to call it worse.
- `sway.py` on this round: 84 % sway, 3.1 swings a second; the 23:18 round gave 88 % and 3.0. The arm sways as before. Not known whether the screws of the wrist motor's holder and the elbow had been tightened by then.
- Four of six balls ended because the bounces got too low (under 1 cm), two left over the edge. At 23:18 it was five of eight and three. So **the bounces dying is the more frequent end**, not the ball running away.
- Bounciness in play .55 to .58 (23:18: .55 to .67).

## 28 Dec 2026, night: worked on in the simulation, the arm did not move

**What others found (searched the web first).** The same project on the same arm exists: [heyskylark/so-101-ping-pong](https://github.com/heyskylark/so-101-ping-pong) gets 2 to 3 bounces a drop, best 10, and its hops die out, too.
Full-arm strokes wore out its elbow and shoulder gears in a day, so ours stay in the wrist. [LiteArm](https://github.com/YuyueZhou711/robotic-pingpong-juggling) does 1,908 hits with a stronger arm.
Two points were useful here: the paddle should already be slowing down when the ball lands, and a simulation only fits once the bounciness is drawn anew at every hit.

**The sway is a play with two sides.** Fitted to the wrist camera's film of three rounds: pushed up, the hand follows stiffly (569 deg/s2 per deg). Pulled down quicker than it sinks by itself it is almost loose (about 1000 deg/s2 at most).
Match with the film .96 to .97 on halves not used for the fit; the encoders alone .49 to .63. `wrist_model.OneSided`, `rhythm.c`.
- So yesterday's plan could not work: every stroke began from rest within .2 s, and this hand needs about .25 s of run-up.

**The new way (`rhythm.c`, `rhythm.py`).** The paddle swings all the time, 3.7 times a second, and the ball lands in step with it. Every tick the next three hits are planned together for five possible hands.
What had to be found out on the way:
- The planner first borrowed from the future: each stroke left the wrist so far ahead of the hand that the next one failed. It now also has a goal for that stretch. 10 in a row went from 35-40 to 60 % in the quick simulation.
- The motor plans its own way to each goal and brakes towards it. Goals are now tried on a model of the motor; with the plain sum the hand chattered.
- Bounciness decides a lot: .73 to .78 gives 90 %, .60 to .66 gives 11 % (quick simulation, falling with speed). The clean drops say .64 to .71 and hardly any fall with speed.

**Is the simulation right this time?**
- Yesterday's program on it: 4.5 hits on average, never 10. On the arm: 5.6 over 14 balls, never 10. The learned bounciness agrees, too.
- The real ball rounds were played through the new estimator: at the first picture after a hit it is .13 to .44 cm off (simulated .17). With the hand taken from the encoders alone it was worse.
- That comparison showed three things I had made too easy: his drops (6 cm/s sideways, 2 cm too near the arm on average), the ball's size in the picture (4 % noise, not 1.5) and the paddle's place (.2 cm, .7 deg). All three are in the standard case now. They cost 20 points.
- Does the play lift the paddle more than the wrist does? No: .92 to 1.01 times as much per degree, from the slow-motion film.

**Wrong turns.** (1) A second pretend arm failed with every new way; its hidden play was switched off by an empty list, so the program compensated for something that was not there. That also shows what happens if the hand changes: it must be known to about 30 %.
(2) I replayed the rounds with the paddle's place of another evening and saw errors of half a centimetre that were not there. (3) A wait loop waited for itself for ten minutes.

**A reviewer without my assumptions read the code before it goes on the arm.** The limits held in 148 random rounds (2 deg a tick, 8 deg off level). It found, now fixed:
- With the paddle waiting still, a hand that lowers the ball was taken for a drop and the paddle stroked at it. A ball that does not fall is now given up within .2 to .4 s.
- Ctrl-C twice left the wrist motor at stiffness 64 and the paddle tilted. Now the motor and the paddle come first, then the files.
- The paddle began to swing unannounced, and "ready" was said before it swung properly. Now the voice says so, and a bell rings in full swing.
- One badly timed ball spoiled the beat of the next three.

**Tuned on the harsher standard case, 40 minutes each.** 10 in a row, 400 to 600 new balls each, all simulated:

| way | first set | tuned | comment |
|---|---|---|---|
| ticks say when to let go, 8 to 11 cm | 75 % | 84 % | 59 % on the very first ball if his timing is off by 55 ms, about 80 % from the third on |
| the same, wrist motor at 48 in place of 64 | | 80 % | at 32 only 58 % |
| paddle waits still, 17 to 23 cm | 62 % | 69 % | no timing needed; from 15 to 17 cm 60 % |
| paddle swings, drop at any moment | 46 % | 44 to 50 % | often out of step: dropped from the list |

- What costs most with the ticks: where the ball lands (+7 points without it), how well the hand is known (+6). 2 cm farther from the arm than on 27 Dec is worth 4 points.
- The camera cannot do more than 30 pictures a second, at any size.
- **Another hand than believed** (screws!): not told 0 to 58 %, told 68 to 77 % if it is firmer, still only 40 % if it is looser. `try_rhythm.py fit` then looks for settings for that hand: a 30 % looser one goes from 46 to 64 % in four minutes.
- So the order at the table: `air --way beat` without a ball, which judges the hand by the film; `fit` if it is another one; then the ball. No screws in between.

![How to let go of the ball](docs/let_go_1228.png)

**None of this has been on the arm.** The simulation repeats what yesterday's program did there (never 10); that is the only reason to believe it for the new one.

## 28 Dec 2026, 11:37: the first test of the new way did not begin

`air --way beat` unfolded the arm, then said "hands and ball away" for three minutes and gave up. Nobody's hand was there. More light was on in the room than at night: wooden bowls, a carton and a blanket behind the table
made 2,700 skin-coloured pixels, the limit was 2,300.
- Now whatever keeps its place for 2.5 s is furniture (`see.Hand`): 56 pixels at most in the same film, real hands still make thousands. The start takes 6 s on that film.
- The same light made the wooden door look like a ball in 40 of 460 pictures. Now a ball only counts over the paddle or close beside it (`see.above`): 0 of 460; of 567 balls of last night, pasted into this morning's room, 564 are found.
- Lesson: every threshold on colour was found at night. A round's film at another time of day is worth looking at before the arm is asked again.

## 28 Dec 2026, 12:03: 26 bounces in a row on the real arm

First 11:57 `air --way beat` without a ball: a made-up ball was hit 79 times; ticks 10 ms, the slowest 13. The film shows a hand a little weaker downwards than at night (F 911 in place of 1031; match .92, fitted .94 to .95), so `hand.json` was written.
`fit` found nothing clearly better (79 % against 77 % in the simulation), the settings stayed.

Then `go --way beat --stiff 64`, 60 s, Felix dropped six balls, room lit, wrist motor back to 32 afterwards:

| ball | hits by the program | bounces counted from the pictures alone | how it ended |
|---|---|---|---|
| 1 | 10 | 8, and one or two at the ends | towards the arm |
| 2 | **24** | **26, none missing in 6.3 s** | over the far edge |
| 3 | 13 | 12 | over the far edge |
| 4 | 12 | 10, and more at the end | not seen any more |
| 5 | 7 | 4 | not seen any more |
| 6 | 3 | | too low |

- Yesterday's best was 8. The aim (10 in a row) is met by balls 2 and 3 on both counts.
- The program counts from its own forecast; the second column looks only for lowest points of the ball in the wrist camera's pictures. For balls 1 and 4 it stays at 8 and 10.
- The ball learned a bounciness of .79 to .82 in four of six cases, not .67, and hops of 10 to 12 cm leave the picture (9 cm). That is where to look next: three of the five long rows ended lengthwise, forwards or backwards.
- One round, six balls. How often it works is not known yet.

## 28 Dec 2026, afternoon: what the 26-bounce round teaches (arm folded)

- **Replay.** The recorded encoders and pictures, put through the program again, give exactly the live round: same phase and hits on all 5,995 steps. So changes can be judged on the real round.
- **Livelier than believed.** With the moving paddle the bounciness is about .75 (each ball had learned .79 to .82), not .67. Every ball began with strokes that were too strong, up to 12 cm; the camera sees 9.
  Beginning with .74 and hops of 7.8 cm in place of 8.8: 79 -> 88 % in the simulation with a ball like today's (500 new balls each), 83 -> 86 % for .66 to .80. **Taken over, not yet on the arm.**
- **The hand under real play** is 10 % firmer than the round without a ball said (match with the film .926 -> .96). `hand.json` now comes from the ball round.
- **The camera reads row by row**: a falling ball is 84 to 108 px high at 50 px width, a rising one 57 to 66, and the circle sticks to the lower end of the smear. Middle of the smear and .05 ms a row: height within a hop .37 -> .22 cm.
  But in the replay the forecast gets only 5 to 10 % better, and not at all right after a hit. Not taken over.
- **The ball's width at full resolution**: lengthwise .55 -> .31 cm on last night's round, .51 -> .58 on today's. Undecided, not taken over.
- Still open: lengthwise the forecast is 1 to 2 cm off, last night .7. Balls 1 to 3 were lost that way.
- **Wrong turns.** A "jump" of 5 cm lengthwise at every hit came from my own stretching of short hops; measured directly there is none. And two tables of the replay were void: a value was halved again with every job.

## 28 Dec 2026, 12:40: tuned to the noise of the real round

- The replay against the simulation: in reality every picture was about twice as far from the forecast (lengthwise 1.05 cm against .50, sideways .19 against .07, height .54 against .36). New case `real` in `try_bounce.py`: size noise 8 %, 2.8 px, twice the kick, bounciness .70 to .80. It gives .97, .21 and .43.
- In that case only about 60 % make 10 in a row (the round itself: 4 of 6 by the program's count). **The 88 % above were too kind.**
- Trusting single pictures less looked good there (60 -> 67 %), but on the recorded round the forecast got worse (height .54 -> .66 cm). Dropped.
- Settings tuned for six minutes in that case: 59.2 -> 62.7 % on 1,200 new balls (+3.4, give or take 1.7), in the kinder case 84 -> 81 %. Taken over.
- What would help most is a better reading of the ball's size: without that noise the lengthwise error falls to a quarter in the simulation.

## 28 Dec 2026, 13:37: 14 balls with the newly tuned settings, worse than at 12:03

- `go --way beat --stiff 64 --seconds 100`, 14 balls. Hits by the program: 3, 4, 3, 2, 1, 3, 3, 8, 11, **27**, 5, 4, 10, 9. **3 of 14 reached 10** (12:03: 4 of 6). Counted from the pictures alone: 4, 3, 4, 3, 0, 3, 5, 3, 12, 15, 1, 4, 8, 10, also 3 of 14; the 27 is not confirmed by the pictures, which show 15 in a row.
- The simulation had said about 60 %. **It is still too kind, and tuning in it did not carry over.** Three things were changed at once (bounciness .74, hop 7.8, new settings), so the round does not say which one hurt. A gap like 4 of 6 against 3 of 14 comes up by luck about 1 time in 12.
- **My mistake:** balls 3, 8 and 12 were bouncing freely and were stopped with "a hand holds the ball": six pictures within 1.5 cm, which low hops also give. Now that takes 3.5 cm of height, or 12 pictures. In the simulation it changes the share that reaches 10 by nothing, so it is not the reason for the weak round.
- Not the reason either: when the balls were let go (28 to 128 ms from the nearest swing; simulated with that scatter still 53 to 64 %), and the forecast errors (the same as at 12:03 or a little smaller).
- Open: the ball rises .4 cm higher after a hit than expected, on both rounds. 9 of the 12 balls that left went over the far edge, 1 over the near one; simulated 2 to 1, so too few to be sure.

## 28 Dec 2026, 14:30: why so few balls reach 10, and a shorter shutter (arm folded)

- **The steering is good enough, the eye is not.** In a simulation with the camera's real flaws the program of 13:37 makes 10 in a row with 32 to 43 % of the balls, as on the arm (7 of 20). Told exactly where the ball is, the same steering makes it with 83 to 86 %. Told so 100 ms late, still 71 %. Tuning the plan further brings nothing.
- **What is wrong with the pictures**, read from the 20 real balls of today: a falling ball is drawn as a streak up to twice as long as wide, and the circle the finder puts there is off by up to 13 px, give or take 15. The pictures are 9 ms later than believed. The rows are read one after the other. The size is off by 10 %.
- Corrected in the program (`juggle.SIGHT`, `see.streak`). Both recorded rounds put through it again: the score of how badly the next picture is foretold falls from 3582 to 2777. Simulated: about 50 % instead of 32 to 43.
- **The cause of the streaks:** left to itself the camera keeps its shutter open for 13 ms (11.6 to 15.1, from the length of 324 streaks; the camera says 15.7). It cannot take more than 30 pictures a second, but the shutter can be set: `exposure.py`, over USB. At 3 to 8 ms it still gives 30 a second. Simulated with sharp pictures: 57 to 64 %, also with a delay 5 ms or a size 4 % wrong.
- New step `juggle.py expose`: a ball held still is seen with six settings, and the shortest one that finds it as well as automatic is kept for `go`. Not yet tried with a ball. The camera goes back to automatic at the end of every round.
- **Tried and dropped:**
  - One large estimate of everything at once (12, then 17 numbers, hits included). Simulated it halved the error of the speed upwards, on the real rounds it foretold worse (3080 to 3190 against 2777), also after fitting. With sharp pictures it is no better than the simple one (61 against 60 %).
  - The room camera as a second eye. It sees forward and back directly, but its ball is 6 to 8 px off up and down against the wrist camera, and its clock was never written down. From now on it is (`scene` in the log).
  - Measuring the streak where its colour has fallen to half. It looked right in the 15 worst pictures and was worse over all of them (11 to 21 px from a free flight, the circle 5 to 7).
  - "The paddle leans further than thought" and "the ball feels only half of the tilt": both came from rough fits.
- Open: the paddle's roll follows the encoder by about 85 %. Small, not built in. Each hit turns the ball by about 1.2 deg at random; that cannot be computed away.
- None of this has been on the arm. The simulated shares were too high twice today.

## 28 Dec 2026, 14:46: 13 balls with the 4 ms shutter: 30 in a row, but only 2 of 13 reach 10

- `juggle.py expose` first: the ball was held too high at the first try (my instruction), so the step now waits until it sees the ball and says "lower". Chosen by hand after that: **4 ms, gain 80**. There the old finder for orange lost up to 8 % of the pictures; a new range of colours finds 76 of 76, and none in 704 without a ball. At 5 to 8 ms the ball's shaded underside looks like the rubber.
- `go --way beat --seconds 100`, 13 balls, hits: 8, 4, 6, 5, 3, 11, **30**, 4, 5, 5, 2, 3, 3. The film shows 31 touches in 8.5 s for the long one: **the longest row so far**. But 2 of 13 reach 10, no better than 13:37 (3 of 14); 12:03 had 4 of 6.
- **My bug:** the streak's three numbers made the lines of the log unequally long, and at the end nothing could be saved. Only films and sound are left of this round. The tests on the pretend arm had never sent such pictures through the loop; now they do, and an odd line no longer costs the round.
- **What the lost balls have in common: 8 or 9 of the 11 flights that can be judged in the film end over the far edge** (13:37: 9 of 12; first written here as 10 of 12, which was too many). Between two hits the real paddle brings the ball back as strongly as the simulated one (-1.0 against -1.2 cm/s per cm) with the same scatter; but there is a constant push forward, +1.9 cm/s a hit, give or take .6. Sideways there is none (+.1).
  - Perhaps the hand: when it meets the ball it seemed to hang lower at the far edge than it was sent, by .2 deg at 12:03 and .8 at 13:37. **Not proven:** the numbers come from playing the round through the program again, whose goals differ from those really sent by 2.5 and 4.7 deg. The wrist also follows more slowly than assumed (16 to 20 ms, not 13), and at 13:37 it stood 2 deg beside its goal all the time (12:03: .3). In the simulation the planner makes up for both, so the cause is not found. Now the program measures the angle at every hit from the encoder and takes it out (`Bouncer.felt`).
  - The other part was **my mistake in this round**: blurred pictures show a flying ball 10 % too small, and I kept that correction for the sharp ones, which show it as large as it is. That put the ball 1 to 2.5 cm too close to the hand. A ball held still cannot show it. Now `exposure.SHARP`.
  - Both put into the pretend arm: lost over the far edge 77, over the near one 16, as on the arm; 10 in a row 42 %. With both corrected 50 to 52 %.
- **The ball's edge instead of its colour patch** (`see.rim`): 64 rays, half strength, a circle drawn out by the flight. The size is steady to 1.5 % instead of 2.9, and the length it is drawn out by gives a shutter of 4.4 to 5 ms. In the simulation the pictures are now no longer what limits the share.
- **Tried and dropped:** a wrong lean (left free, the program finds the same 8 to 9 deg, and 1 to 3 deg more fit worse); balls dropped off the middle (they were not); a motor with less strength (would explain the direction, but not with a limit the servo really has); a full disc as the finder's condition (never met).
- Not yet on the arm.

![The ball's edge at 4 ms: green counts, red does not, turquoise is the circle used in the round](docs/edge_4ms_1228.jpg)

## 28 Dec 2026, 15:14: 5 of 11 reach 10, 34 in a row

- `go --way beat --seconds 100` with the corrected size, the edge finder and `felt`. Hits: 2, 11, **34**, 14, 1, 3, 1, 4, 2, 12, **27**. The film shows 35, 27, 14 and 12 touches for four of the five long rows (9 for the row of 11, with a quarter of its pictures empty). **34 is the longest row so far**, and 5 of 11 the best share of a long round (12:03: 4 of 6, 13:37: 3 of 14, 14:46: 2 of 13; together 14 of 44).
- The push forward is down from +2.0 to +1.1 cm/s a hit, give or take .9, but 8 of the 9 balls given up as leaving still went forward. Forward the hits scatter twice as much as sideways (8.0 against 3.8 cm/s), and neither the time of the hit nor the angle of the hand at it explains that.
- **Where the balls came down decided most:** within 2.5 cm of the middle 11, 34, 14 and 27 hits (but also 1 and 4); 3.5 to 5 cm off it 2, 1, 2 and 12.

**Improved on the Mac afterwards, not yet on the arm:**

- **The program was blind in a third of the pictures** (472 of 733 in play found). The finder wanted the whole ball: it dropped balls cut off by the upper edge and balls whose colour runs into the rubber, and sometimes took the logo or the rubber's edge for a ball. `see.sharp` begins from every patch of the ball's colour and keeps the circle with the most clean edge: 581 of 733; in most of the others the ball is out of sight. Tested by cutting off 392 whole balls: with 60 % left the size is off by 1.6 %, with 40 % by 4 %, so cut balls count less (`Bouncer.cut`).
- Played through the program again, it now knows the ball's place forward to .25 cm instead of .41 before the next picture comes (80 %: .64 instead of 1.00). Same round, same 267 whole balls.
- In the simulation: with the old finder 36 % make 10 in a row, with the new one 54 to 60 %. What is left: the bounce goes off by about 1.3 deg to a random side (without that 81 %), and part of the flight is above the picture.
- The program says after a short row how to let go the next ball ("Closer to the arm."), when it came down more than 2.5 cm off.
- The aim is now the rubber's middle (-.3 cm). The rubber runs from -7.0 to +6.4 cm; the simulation believed in 7 cm on both sides. In the simulation it makes no difference.
- **Tried and dropped:** another rhythm, height or strength. 42 mixes on the same balls looked up to 3 points better, on 400 fresh ones 2 to 4 points with an uncertainty of 2.5 each: left as it is. The first new finder fell for the logo and, later, for the wooden table in the corner; both are in the tests now. About 7 % of the circles are still unsure: quick balls drawn out by their flight, above all with the logo at the edge (last picture). Marking circles down when the ball's colour goes on outside them moved 14 of 844 and predicted no better (.28 cm against .25): taken out again.

![Balls the program did not see before: with the logo, cut off, in quick flight; the last one is still wrong](docs/whole_ball_1228.jpg)

## 28 Dec 2026, 17:43: 1 of 12 reaches 10; a tilt works only half as well as thought

- `go --way beat --seconds 100 --stiff 64` with the finder that also sees cut-off balls. Hits by the program: 26, 4, 2, 5, 6, 4, 3, 2, 2, 6, 5, 2. **1 of 12 reached 10** (15:14: 5 of 11). The row of 26 ended in hops of 1.7 cm and was not checked against the film. The better finder did not bring what the simulation had promised (54 to 60 %). 1 of 12 against 5 of 11 comes up by luck about 1 time in 14. All five rounds of the day: 15 of 56 balls made 10, and 34 of 56 were lost within the first 5 hits.
- Nothing was broken: timing, light, the paddle's place, its lean and the cameras' clocks were as at 15:14, motors at 30 to 41 °C.

**The room camera as a judge.** It finds the ball in about two of three pictures, mostly near the top of the flight, where the wrist camera is blind, and its flights are smooth to half a pixel. Lens and vertical come from the sheet of paper on the table, its place from the paddle's outline, and then every hit, both cameras and gravity are solved together (`runs/room_camera_study`, not in the repository).

![Half a second of the long row, 15:14, as the room camera found the ball](docs/room_track_1228.jpg)

- **Main finding: a sideways tilt of the paddle sends the ball only about half as far as the program reckoned** (.46 to .68 in six versions of the solution, each give or take .15; forward about the same, but give or take .5). The ball also keeps about three quarters of its sideways speed at a hit.
- Checked without the room camera: the real rounds, seen by the wrist camera alone, lie 9 to 10 steps away from simulated ones in which the tilt works fully, and 3 to 5.5 from those in which it works by a fifth to a half. More random scatter does not explain it (9).
- Why is open. The paddle may turn less than its motor (the outline gives a share of .5 to .7, far too unsure to say), or the rubber does it.
- This morning's note "the ball feels only half of the tilt: came from rough fits" was wrong to drop it.
- **Put into the simulation (`weak` in `try_bounce.py`), the settings of 17:43 make 10 in a row with 29 to 32 % of the balls, as on the arm (27 %).** Before, it said 56 %. So for once it can be tuned in.

**Changed (on the arm at 20:04, see below):** the program reckons with .6 of the tilt (`Bouncer.work`), answers the ball's speed more strongly (kv .28 to .45, kp .78 to 1.05), hops a little lower (7.9 to 6.7 cm) and trusts its forecast through a hit less.

| pretend arm, 300 fresh balls each | 17:43 | now |
|---|---|---|
| tilt works by .35 to .6 | 29 % | 44 % |
| by .2 to .6, with the arm's exact settings | 32 % | 47 % |
| by .2 to .4 | 20 % | 30 % |
| fully | 54 % | 58 % |
| duller ball | 27 % | 30 % |
| ball let go badly | 24 % | 32 % |

Each difference is sure to about 3 points. All rows but the second were run with the aim and two small settings a little different from the arm's. The best settings lie on a flat top: eight other mixes came within 6 points. About 3 of 10 balls are still lost within 5 hits.

**Tried and dropped:**
- **The room camera as a second eye while playing.** With the calibration taken from the other round it knows the ball no better before a hit than the wrist camera alone (forward speed r .62 against .56, place .91 against .91). Taken out again.
- "The hand swings 25 % wider than believed": came from dark films, in which only the tripod could be followed.
- Placing the room camera by the ball alone: several places fit equally well. Measuring the outline's error on the paddle instead of in the picture: the fit slid into a camera lying in the paddle's own plane.
- Rows read one after the other, late pictures: neither explains what is left over (about 9 px up and down in the wrist camera).
- The wrist camera sits 17 cm from the paddle's middle with a longer lens, not 14 cm as believed. Near the middle the two errors cancel; 5 cm away from it the ball is .6 cm further out than thought. Corrected, the forecast got no better, so it is left as it is.
- With the new idea of a hit the first picture after a bounce is foretold as well as before, not better (.27 cm against .26). It comes too soon after the hit to show the difference.

## 28 Dec 2026, 20:04: 212 in a row

- `go --way beat --seconds 100 --stiff 64` with the changes of the entry above. Hits by the program: **212**, 21, 7, 4, 18, 2. 3 of 6 balls made 10. The long row lasted 45.8 s, 4.6 hits a second, hops of 5 to 6 cm.
- **Counted three more times, because 212 was hard to believe.** The phone's sound: 212 knocks around 1000 Hz, every one within 30 ms of a hit the program counted, longest gap 273 ms. The room film alone: 207 to 211 ups and downs, depending on how clear a dip has to be. In the pictures the ball's shadow is away from the ball all the time. The tripod's microphone was no use this time (38 of 212 matched, the ticks played over the knocks). Balls 2 and 5: 18 and 16 in the film, 21 and 18 by the program.

![Eight pictures in a row from the long row, a quarter of a second](docs/row_212_1228.jpg)

**Which change did it?** Every change undone alone, and every one alone on the settings of 17:43. Simulated arm with a tilt that works by .2 to .6, 320 balls each, 12 s, give or take 3:

| | undone alone | alone on 17:43 |
|---|---|---|
| (all new 49 %, all as at 17:43 37 %) | | |
| program reckons with .6 of the tilt | **34 %** | 38 % |
| stronger answer to place and speed | 43 % | 33 % |
| hops 6.7 instead of 7.9 cm | 43 % | 40 % |
| grip .37 | 48 % | 33 % |
| less trust in the forecast through a hit | 51 % | 34 % |
| hanging hand learned faster | 46 % | 33 % |
| less sure of the lean at the start | 46 % | 32 % |
| slower learning of a constant push | 48 % | 32 % |

The tilt share matters most, and the stronger steering only pays together with it.

**How the balls ended.** Five of six left along the handle: balls 1, 3 and 6 over the far edge, 2 and 5 towards the arm. Ball 4 never got going (hops of 1 to 2 cm). None left sideways.

**How high the balls were let go**, from the program's first sight of them, all rounds of the day with a log, 35 balls: up to 11 cm 10 of 24 made 10, from higher 1 of 11. The drops of this round were at 8 to 13 cm, the long row began at 8. New picture for the table: `docs/let_go_low_1228.png`, 5 to 8 cm.

## Not yet verified
- Everything on the real arm: delay, friction of the wrist roll, whether the jaws hold a paddle, heat, the sign of the roll.
- Real pictures of a real ball on a real paddle.
