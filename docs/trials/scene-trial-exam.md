# Scene trial, first final test

The program had to learn three robot arms from random camera positions in three new backgrounds, with one webcam. It
did not pass (2026-12-29): from the recommended camera positions it learned all six joints in only 3 of 10 runs, and 8
of 10 were required.

No joint reported as learned was wrong by more than 5 degrees, and the accuracy requirements were met.

19 of the 20 runs finished. The last one (test run 419, a random camera position) did not end in two tries of up to 75
minutes, and counts as nothing learned. The later program of the second final test ends it in about 20 minutes and
learns four joints, none wrong.

A **joint** is a place where two parts of an arm move against each other, and its **axis** is the line it turns about.
A **recommended camera position** is near the one that worked in earlier tests: 20 degrees around the arm, 25 degrees
up, 2 arm lengths away.

## Result

Each row is one requirement. The median is the typical value: half of the values are smaller. Tip error is the
distance between the learned and the true position of the arm's tip, as a share of the arm's length when stretched
out.

| Requirement | Limit | Result | Met? |
|---|---|---|---|
| Joints reported as learned that are wrong by more than 5 degrees, all runs | 0 | 0 | met |
| Median axis error of the learned joints, recommended camera positions | 0.5 degrees | 0.39 | met |
| Median tip error, recommended camera positions | 2% of arm length | 0.52% | met |
| Runs with all six joints learned, recommended camera positions | 8 of 10 | **3 of 10** | **missed** |

The next table gives the 10 runs at recommended positions, one per row.

| Test run | Arm | Background | Joints learned (of 6) | Median axis error (degrees) | Median tip error (share of arm length) |
|---|---|---|---|---|---|
| 401 | TM12 | brick | 5 | 0.13 | 0.4% |
| 402 | TM12 | tiles | 6 | 0.23 | 0.2% |
| 403 | TM12 | screens | 0 | - | 94% |
| 404 | TM12 | brick | 6 | 0.33 | 0.2% |
| 405 | SO-101 | tiles | 5 | 0.39 | 2.1% |
| 406 | SO-101 | screens | 0 | - | 475% |
| 407 | SO-101 | brick | 5 | 0.57 | 0.5% |
| 408 | CR10 | tiles | 6 | 0.94 | 0.5% |
| 409 | CR10 | screens | 0 | - | 6266% |
| 410 | CR10 | brick | 4 | 0.75 | 0.2% |

The axis error in the requirements table is the typical value of the seven runs that learned at least one joint. The
tip error there is that of all ten.

## What happened

- **Changing screens on the wall stopped the program.** It learned no joint in any of the six runs with screens. It
  said so and gave no wrong answer. It took the changing pictures for parts of the machine.
- **Brick wall and tiled table:** 3 of 7 runs at recommended positions learned all six joints. In the other four, one
  or two joints at the end of the arm stay not learned. Their true errors are 0.4 to 3.3 degrees, but the program
  could not be sure: calculations from parts of the data differed by 3.05 to 5.54 degrees, and the limit is 3.
- **Random camera positions:** 3 of 9 runs learned all six joints. In the six others no joint was learned. Three of
  those have the screens. The others stand 2.2 to 2.5 arm lengths away, 10 to 15 degrees up, with a wide lens view of
  75 degrees.
- **The arm that the program had never seen (TM12) was learned as well as the others.** It has all six joints in two
  of its three runs without screens at recommended positions, and in two of three at random positions.

## Test rules (written on 2026-12-29, before any run)

These rules add the details of step 4 to [the first plan](scene-trial.md) and [the second plan](scene-trial-2.md).

- The program did not change during the test (tag `exam-freeze`). The test ran once.
- A program drew the camera positions at random, once. They are in `scene-trial-exam-runs.txt`.
- One simulated cheap webcam, 1280 x 720, with noise, blur, unstable focus and new random faults for each run.
- **New arm:** the Techman TM12, with the same simple gripper (two-finger hand) as the CR10, because the camera cannot
  see the bare round end of the arm turn.
- **New backgrounds:** a brick wall, a table with two-colored tiles, and a checked cloth with changing screens on the
  wall. Nobody had tuned the program on them.
- No run has the camera position of an earlier run.

The runs form two groups of ten. Each row is one group.

| Camera positions | Direction (degrees) | Height (degrees) | Distance (arm lengths) | Lens view (degrees) | Used for |
|---|---|---|---|---|---|
| Recommended | 10 to 35 | 20 to 35 | 1.7 to 2.2 | 50 to 65 | All requirements |
| Random | 40 to 355 | 5 to 50 | 1.3 to 3.0 | 45 to 75 | The requirement on wrong joints only; other values are reported |

Each group has four runs with the TM12, three with the SO-101 and three with the CR10.

## Requirements to pass

- No joint is reported as learned when it is wrong by more than 5 degrees: all 20 runs.
- Median axis error at most 0.5 degrees, over all runs at recommended positions.
- Median tip error at most 2% of the arm's length, over all runs at recommended positions.
- All six joints learned in at least 8 of the 10 runs at recommended positions.

## After the test: backgrounds that change by themselves

These runs do not count for the test. The program now looks at the starting position again after each motor's first
movements. What changed there changed without the machine, so the program follows no spot on it.

The change was developed on a new background, "film", in which soft colored shapes drift over the whole wall. Then
runs with screens were repeated. Each row is one run. "-" means that the run has no earlier result.

| Arm | Background | Direction (degrees) | Height (degrees) | Distance (arm lengths) | Joints learned before the change | Joints learned after | Median axis error after (degrees) |
|---|---|---|---|---|---|---|---|
| SO-101 | film | 20 | 25 | 2.0 | - | 6 | 0.17 |
| SO-101 | film | 25 | 30 | 1.9 | - | 6 | 0.24 |
| CR10 | film | 20 | 25 | 2.0 | - | 6 | 1.06 |
| CR10 | film | 30 | 20 | 2.1 | - | 6 | 0.78 |
| SO-101 | person who walks by | 20 | 25 | 2.0 | - | 6 | 0.31 |
| CR10 | plain | 20 | 25 | 2.0 | - | 6 | 0.52 |
| TM12 | screens | 35 | 20 | 2.0 | 0 | 6 | 0.31 |
| TM12 | screens | 205 | 10 | 2.6 | 0 | 6 | 1.03 |
| CR10 | screens | 310 | 30 | 2.0 | 0 | 6 | 0.52 |

## Reproduce

Tag `exam-freeze`. The runs are in `scene-trial-exam-runs.txt` and every run is one line in
`scene-trial-exam-results.csv`. One run is:

    NEURAL=models/locotrack \
      cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

The change for moving backgrounds is in `by_itself.rs`.
