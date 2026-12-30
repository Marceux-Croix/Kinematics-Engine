# Learning closed rings of four bars from webcam pictures (2026-12-29)

The program watched simulated four-bar rings with webcams and tried to learn how they move. When it gives an answer,
the answer is accurate for how the joints turn, but in more than half of the recordings it gives no answer.

A **four-bar ring** (in engineering, a four-bar linkage) is four bars joined in a closed loop. One motor turns one
bar, called the crank. The other joints have no motor and follow along. A **joint** is a place where two bars turn
against each other.

![A simulated four-bar ring](new-machines/fourbar.jpg)

A picture from the simulated webcam: a ring of bars, moved by one motor.

The numbers on this page come from the first recordings, with an earlier version of the program. The
[final test](../trials/four-bar-test.md) with 20 new rings had 22 answers in 40 runs, and all of them were right.

## Main result

- With one webcam the program gives an answer for 9 of 20 recordings, with two webcams for 4 of 10.
- In all 13 answers, the joints without a motor are right within 0.44 degrees (limit 2).
- One of the 13 answers puts a bar in the wrong place.
- The goal of an answer for 8 of 10 is not met. This goal belongs to the four-bar stage (M5) of
  [the roadmap](../../ROADMAP.md).

## Which rings were learned

Ten rings (numbered 0 to 9) were each recorded three times: twice with one webcam, with different random webcam
faults, and once with two webcams. "Learned" means that the program gives an answer. "Not learned" means that it says
it is not sure.

| Ring number | One webcam, first recording | One webcam, second recording | Two webcams |
|---|---|---|---|
| 0 | learned | learned | learned |
| 1 | learned | learned | learned |
| 2 | not learned | not learned | not learned |
| 3 | not learned | not learned | not learned |
| 4 | learned | not learned | not learned |
| 5 | not learned | not learned | not learned |
| 6 | learned | learned, position wrong | learned |
| 7 | not learned | not learned | not learned |
| 8 | learned | learned | learned |
| 9 | not learned | not learned | not learned |

## How far off the joints without a motor were

Each number is the largest error over the whole motion, in degrees, compared with the true ring. These errors are
listed for all recordings, also those that the program says it is not sure of. "No value" means that the program did
not find the ring or its motion.

| Ring number | One webcam, first recording | One webcam, second recording | Two webcams |
|---|---|---|---|
| 0 | 0.14 | 0.06 | 0.44 |
| 1 | 0.13 | 0.18 | 0.13 |
| 2 | no value | no value | 1.09 |
| 3 | no value | 0.45 | 7.11 |
| 4 | 0.21 | 0.34 | 0.12 |
| 5 | 1.13 | 0.88 | 0.91 |
| 6 | 0.05 | 0.34 | 0.05 |
| 7 | no value | no value | 0.28 |
| 8 | 0.38 | 0.38 | 0.15 |
| 9 | 0.80 | 1.02 | 0.46 |

Of the 30 recordings, 24 are within 1.13 degrees. One is 7.11 degrees wrong, and five have no value. All six of
these are "not learned".

## How far off the bars were, in the 13 answers

Each row is one answer. The errors are the largest over all bars. The position error is a share of the size of the
machine.

| Ring number | Recording | Bar direction error (degrees) | Bar position error | A bar in the wrong place? |
|---|---|---|---|---|
| 0 | One webcam, first recording | 0.59 | 0.2% | no |
| 0 | One webcam, second recording | 1.53 | 0.5% | no |
| 0 | Two webcams | 0.61 | 0.4% | no |
| 1 | One webcam, first recording | 0.42 | 0.3% | no |
| 1 | One webcam, second recording | 0.40 | 0.5% | no |
| 1 | Two webcams | 0.42 | 0.3% | no |
| 4 | One webcam, first recording | 0.38 | 0.2% | no |
| 6 | One webcam, first recording | 0.92 | 0.9% | no |
| 6 | One webcam, second recording | 1.28 | 15.8% | **yes** |
| 6 | Two webcams | 0.92 | 0.9% | no |
| 8 | One webcam, first recording | 0.64 | 0.8% | no |
| 8 | One webcam, second recording | 0.86 | 0.8% | no |
| 8 | Two webcams | 0.62 | 1% | no |

The wrong answer (ring 6, second recording) has all bar directions right within 1.3 degrees, but one bar sits 16% of
the machine's size from its true place. The program reports it as learned. In this run it placed the whole machine
32% too near the camera. The joint without a motor is still right within 0.34 degrees.

## Why the other rings were not learned

The crank is the hardest part. It is short and mostly hidden behind the next bar. Of 37 to 169 moving spots that one
webcam follows, only 5 to 34 are on it, and few of those follow it well.

- **Rings 4, 5 and 9:** the webcams look nearly straight at the flat plane that the ring moves in. A tilt of that
  plane then hardly changes the picture. The program calculates from two halves of the data, and they must agree on
  the lines that the joints turn about within 3 degrees. In an earlier version of the program, the halves were up to
  3.4 degrees (ring 4) and 6.2 degrees (ring 5) from the full answer, although they agreed on the joints without a
  motor within 0.5 and 1.4 degrees.
- **Ring 5 with two webcams:** the program computes a lens that is zoomed in far too much, so it does not trust it.
- **Ring 2:** the program mixes up the spots of the two bars near the pin that joins them.
- **Rings 3 and 7:** the first webcam sees the ring nearly from its edge, and its spots spoil the answer.

## Machines that only look like a ring

The program must not report a ring where there is none, and it never did. These test machines have the same bars as
the rings, but gears turn them and no loop is closed. The program said "not learned" for 27 of 30 recordings.

| Machine number | One webcam, first recording | One webcam, second recording | Two webcams |
|---|---|---|---|
| 0 | not learned | not learned | not learned |
| 1 | not learned | learned | not learned |
| 2 | not learned | not learned | not learned |
| 3 | not learned | not learned | not learned |
| 4 | not learned | not learned | not learned |
| 5 | not learned | not learned | not learned |
| 6 | not learned | not learned | not learned |
| 7 | not learned | not learned | not learned |
| 8 | not learned | learned, position wrong | learned |
| 9 | not learned | not learned | not learned |

The three answers were as follows. Errors are the largest over all bars.

| Machine number | Recording | Bar direction error (degrees) | Bar position error |
|---|---|---|---|
| 1 | One webcam, second recording | 0.61 | 0.3% |
| 8 | One webcam, second recording | 0.30 | 8.2% |
| 8 | Two webcams | 0.72 | 0.7% |

So 2 of the 60 recordings (rings and these machines together) give a wrong position, and none gives a wrong
direction, joint kind or loop.

## Tests without pictures

With perfect knowledge of where the spots are (plus small random noise of 0.3 pixels) from one camera, the program
did much better, and no answer was wrong. "Turn" is how far the motor turns to each side.

| Machines tested | Turn to each side (degrees) | Right | Not learned | Wrong |
|---|---|---|---|---|
| 12 four-bar rings | 69 | 11 | 1 | 0 |
| 12 machines that only look like a ring | 69 | 10 | 2 | 0 |
| 30 four-bar rings | 46 | 28 | 2 | 0 |
| 30 machines that only look like a ring | 46 | 21 | 9 | 0 |

A larger set of 240 machines (four turn sizes, 30 of each kind) was not finished with this program version. Of that
set, 30 rings with a turn of 17 degrees to each side did run: all 30 stay not learned.

With two cameras 60 degrees apart and a turn of 69 degrees, 4 of 4 rings were right. Of 4 machines that only look
like a ring, 1 was right and 3 not learned, although one camera alone learns them: the second camera sees some
machines from the edge, and its spots then spoil the answer.

The program can choose which motor positions to look at. On 23 machines it needed 51 moves in total to learn each one
when it chose the positions where its possible answers differ most, and 84 moves with random positions.

## Limits of this result

Two settings of the program were chosen while looking at these recordings, so the result is not an independent test
of them: how far the turn of one bar may differ from the machine's turn (`own_motion.rs`), and a weak preference for
a usual webcam lens (`solver.rs`). The simulated webcam has that usual view angle of 55 degrees, so this preference
helps more here than it would with a different webcam. That was not tested.

## Conditions

- The rings are simulated (`fourbar:<seed>`). The machines that only look like a ring are `fourbar-open:<seed>`.
- The simulated webcam is cheap (noise, blur and unstable focus), with a view angle of 55 degrees and 1280x720
  pixels. It stands two machine lengths away, 25 degrees up.
- The direction of the first webcam is 30 degrees plus 40 for each ring number. The flat plane of the ring faces
  direction 50 degrees, so rings 3 and 7 show it to the first webcam nearly from its edge.
- The second webcam stands 60 degrees farther around.
- The motor turned 69 degrees to each side, step by step. The neural network spot follower was used.
- The first recording was made with an earlier version of the program, the second after changes to the calculation.
  Both were then calculated again with one version of the program that did not change during the test.

## Reproduce

Make the recordings, or calculate from them again when the folder `SEEN` has them:

    SEEN=<folder> NEURAL=<folder of the tracker> \
      cargo run --release -p learner --example machine_trial -- fourbar:0 30 25 2.0 55 0
    SECOND=60 SEEN=<other folder> NEURAL=<folder of the tracker> \
      cargo run --release -p learner --example machine_trial -- fourbar:0 30 25 2.0 55 0

The words are the machine, direction, height, distance, view angle and webcam test run number. The directions of
rings 0 to 9 are 30, 70, 110, 150, 190, 230, 270, 310, 350 and 30. The second recording uses webcam test runs 100 to
109. The comment at the top of `machine_trial/main.rs` explains the output line.

Tests with exact spot positions (`REACH` is the turn in radians; 0.8 radians is 46 degrees):

    cargo test --release -p estimator --test linkage
    REACH=0.8 cargo test --release -p estimator --test linkage -- --ignored --nocapture
    cargo test --release -p estimator --test telling_pose

The first recordings were made with commit `111bb9f`. The results come from the tag `exam-freeze`.
