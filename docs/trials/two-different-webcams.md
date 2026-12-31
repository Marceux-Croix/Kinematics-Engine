# Test: two different webcams

**Two different webcams work together** (2026-12-31). The program learned the whole arm in 14 of 16 runs, and no joint was
wrong. Both incomplete runs had the same camera position and the same arm. You do not have to tell the program that the
webcams differ.

All earlier tests with two webcams used two of the same kind. At home, the second webcam is often another model, for example
the one that is built into a laptop. It then has another picture size, another view angle and another sharpness.

## What was tested

Eight camera positions of the [sixth final test](scene-trial-exam-6.md), with three robot arms, each with two pairs of webcams.
The second webcam stands 60 degrees around the arm from the first. All webcams have the faults of a cheap webcam, and in the
small picture every pixel covers more of the scene.

| Pair | First webcam | Second webcam |
|---|---|---|
| A | 1920 x 1080 pixels, view of the test run (50 to 65 degrees) | 1280 x 720 pixels, wide view of 78 degrees |
| B | 1280 x 720 pixels, view of the test run (50 to 65 degrees) | 1920 x 1080 pixels, narrow view of 48 degrees |

The **view** is the angle between the left and the right edge of the picture. A **joint** is a place where two parts of an arm
move against each other.

## Result

The last three columns are the same eight positions in the sixth final test. The median is the typical value: half of the
values are smaller. The tip error is a share of the arm's length.

| | Pair A | Pair B | Two webcams 1920 | One webcam 1920 | One webcam 1280 |
|---|---|---|---|---|---|
| Runs with all six joints learned | 7 of 8 | 7 of 8 | 8 of 8 | 7 of 8 | 4 of 8 |
| Wrong joints | 0 | 0 | 0 | 0 | 0 |
| Median axis error | 0.19 degrees | 0.19 degrees | 0.13 degrees | 0.18 degrees | 0.20 degrees |
| Median tip error | 0.13% | 0.09% | 0.07% | 0.13% | 0.18% |
| Median time | 16 minutes | 14 minutes | 17 minutes | 12 minutes | 11 minutes |

- **Two equal webcams with large pictures are still the best**, but the difference is small.
- **A second webcam helps a small one much.** One webcam of 1280 x 720 pixels alone learned the whole arm in 4 of these 8
  positions.
- **The incomplete runs.** Both are the CR10 arm in front of the window (run 1309). The program learned 4 of 6 joints and said
  of the others that the surface is too plain to follow. This position is hard for every webcam: one webcam alone also missed a
  joint, and two equal webcams needed 43 minutes.

Eight positions are few. This test shows that different webcams work, and not how often they work.

## Every run

Each cell gives the joints learned (of 6) and the median axis error in degrees.

| Test run | Arm | Background | Pair A | Pair B | Two webcams 1920 | One webcam 1920 | One webcam 1280 |
|---|---|---|---|---|---|---|---|
| 1301 | TM12 | plants | 6, 0.17 | 6, 0.24 | 6, 0.07 | 6, 0.18 | 6, 0.37 |
| 1303 | CR10 | posters | 6, 0.43 | 6, 0.70 | 6, 0.41 | 6, 0.34 | 4, 0.38 |
| 1305 | SO-101 | brick | 6, 0.08 | 6, 0.13 | 6, 0.10 | 6, 0.14 | 5, 0.12 |
| 1307 | TM12 | plants | 6, 0.27 | 6, 0.17 | 6, 0.14 | 6, 0.36 | 5, 0.06 |
| 1309 | CR10 | window | 4, 0.26 | 4, 0.30 | 6, 0.49 | 5, 0.83 | 5, 0.53 |
| 1311 | SO-101 | carpet | 6, 0.09 | 6, 0.11 | 6, 0.11 | 6, 0.05 | 6, 0.13 |
| 1313 | TM12 | workshop | 6, 0.05 | 6, 0.10 | 6, 0.02 | 6, 0.03 | 6, 0.06 |
| 1315 | CR10 | screens | 6, 0.20 | 6, 0.22 | 6, 0.14 | 6, 0.19 | 6, 0.28 |

All values are in `two-different-webcams-results.csv`.

## How the program handles different webcams

- It calculates a lens for each webcam on its own.
- It follows the points in the pictures of each webcam on their own, so the sizes do not have to match.
- It expects one usual point error for all webcams: that of the widest picture. For the smaller picture this limit is a little
  too generous.
- The webcam with the most points leads the calculation. When its first solution does not explain the pictures, the other
  one leads ([method](../methods/calculation.md#several-cameras)).

## Reproduce

    NEURAL=models/locotrack SECOND=60 SOFT=1 WIDTH=1920 SECOND_WIDTH=1280 SECOND_VIEW=78 \
      cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

For pair B, use `WIDTH=1280 SECOND_WIDTH=1920 SECOND_VIEW=48`. The words of each run are in the results file.
