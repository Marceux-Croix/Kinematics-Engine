# Scene trial: does the camera position or background matter?

This is the first test plan for learning simulated robot arms from different camera positions and backgrounds. Its
first step did not pass: no camera position worked for both arms in every run.

[The second plan](scene-trial-2.md) replaced it from then on. Of the two final tests that followed, the
[first](scene-trial-exam.md) did not pass and the [second](scene-trial-exam-2.md) passed (both 2026-12-29). A
[third](scene-trial-exam-3.md) is planned. The results of the earlier steps are in
[the findings](scene-trial-findings.md).

The plan was written on 2026-12-28, before any run. Its requirements to pass did not change after that day.

A **joint** is a place where two parts of an arm move against each other. Its **axis** is the line it turns about.

## Arms

Each row is one simulated arm with the shape of a real robot.

| Arm | Look | Used in |
|---|---|---|
| SO-101 | Black, angular, small | Steps 1 to 3 |
| Dobot CR10 | White, smooth, 1.3 m | Steps 1 to 3 |
| Techman TM12 | Not used before step 4 | Step 4 only |

The shapes and joints are the makers' own, under Apache 2.0, MIT and BSD-3 licenses. The light is normal room light.
The camera is the simulator's cheap webcam: 1280x720 pixels, noise, unstable focus, compression and repeated
pictures. No arm has added marks.

## Steps

Each row is one step of the test.

| Step | What changes | What stays fixed | Runs |
|---|---|---|---|
| 1. Camera position | 12 positions: 4 directions, 3 heights and 3 distances, spread so that each value comes up equally often | Plain background | 48 (12 positions, 2 arms, 2 repeats) |
| 2. Background | Plain, wood, full desk, shelf, a pattern in the color of the arm, a person who walks behind | One good and one weak camera position from step 1 | 24 (6 backgrounds, 2 arms, 2 positions) |
| 3. Random mixes | Arm, camera position, background, lens and webcam faults | Nothing | 40 |
| 4. Final test | All three arms, new camera positions, new backgrounds | The program | 20 |

- Each arm starts in a free pose, as a person would place it: every joint can turn 29 degrees in every mix of
  directions without reaching a stop or the table.
- The lens has a view angle of 55 degrees in step 1. Distances are in arm lengths. Directions and heights are angles
  in degrees around the middle of the arm.

The next table gives the 12 camera positions of step 1. Each cell is the distance in arm lengths for that direction
and height.

| Direction (degrees) | Height 5 degrees | Height 25 degrees | Height 50 degrees |
|---|---|---|---|
| 20 | 1.3 | 2.0 | 3.0 |
| 110 | 2.0 | 3.0 | 1.3 |
| 200 | 3.0 | 1.3 | 2.0 |
| 290 | 1.3 | 2.0 | 3.0 |

## Measured in every run

- Joints learned, out of six.
- Joints reported as learned whose axis is wrong by more than 5 degrees.
- The typical (median) axis error of the learned joints: half of the errors are smaller.
- The median and largest error of the position of the arm's tip.
- Spots on the arm, and the share of them that the program can follow.
- Time to learn.

## Requirements to pass

| Requirement | Applies to |
|---|---|
| No joint is reported as learned when it is wrong by more than 5 degrees | Every run of every step |
| Median axis error at most 0.5 degrees | The median of all runs at good camera positions, steps 2 to 4 |
| Median tip error at most 2% of the arm's length when stretched out | The median of all runs at good camera positions, steps 2 to 4 |
| All joints learned in at least 80% of the runs | Good camera positions, steps 2 to 4 |

A camera position is "good" when all joints are learned in both repeats for both arms in step 1. If no position is
good, the trial stops after step 1 and the program needs work first.

## Rules

- Problems are fixed between steps 1 to 3, never on the backgrounds of step 4.
- Step 4 runs once. Its figures are the ones to quote.
- A recording of a real SO-101 (`lerobot/svla_so101_pickplace`, Apache 2.0) checks that the simulation is not too
  easy: the tracker (the part that follows spots) must keep a similar share of spots on the simulated SO-101 as on the
  real one, for the same movement. [The comparison](../evidence/README.md) is on the test results page.

## Output

- `docs/trials/scene-trial-results.csv`: one line for each run, failed runs included.
- Short videos of the best, the typical and every failed case.
- A map of good and bad camera positions, for the advice that the program gives.

## Reproduce

One run is:

    cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

The variable `NEURAL=models/locotrack` uses the neural network tracker, `SECOND=<angle>` adds a second webcam, and
`SEEN=<folder>` keeps what the camera saw. The comment at the top of
`crates/learner/examples/scene_trial/main.rs` lists all variables.
