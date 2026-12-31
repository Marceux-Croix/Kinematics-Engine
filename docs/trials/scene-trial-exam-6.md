# Scene trial, sixth final test (plan)

This test shows how well the present program learns robot arms. Three things changed after the
[fifth final test](scene-trial-exam-5.md): the check for points that drift together, the search for the order of the joints,
and the speed of the solver. So the numbers of that test are not proven for this version. The rules below were written on
2026-12-31, before any run. The results come onto this page.

A **joint** is a place where two parts of an arm move against each other, and its **axis** is the line it turns about.

## Test rules

- The program does not change during the test (tag `exam-6-freeze`). The test runs once, and every run is reported.
- A program drew the 30 camera positions at random, once. They are in `scene-trial-exam-6-runs.txt`. No arm has a
  camera position that it had in an earlier final test.
- Runs 1301 to 1320 are at recommended positions: 10 to 35 degrees around the arm, 20 to 35 degrees up, 1.7 to 2.2 arm
  lengths away, with a view of 50 to 65 degrees. Runs 1321 to 1330 are at random positions: any direction, 5 to 50
  degrees up, 1.3 to 2.9 arm lengths away, with a view of 45 to 75 degrees.
- Every position runs three times: with one webcam of 1920 x 1080 pixels, with two of them 60 degrees apart, and with
  one webcam of 1280 x 720 pixels.
- The arms and the faults of the webcams are those of the fourth final test.
- The backgrounds are **not** new. They are the 15 busy ones of the earlier final tests, each used twice, in random
  order. The camera positions and the webcam faults are new.

## Requirements to pass

They are the same as in the fourth and the fifth final test. Each of the three kinds of runs is judged on its own.

| Requirement | Limit |
|---|---|
| Joints reported as learned that are wrong by more than 5 degrees, all 30 runs | 0 |
| Median axis error, recommended camera positions | 0.5 degrees |
| Median tip error, recommended camera positions | 2% of arm length |
| Runs with all six joints learned, recommended camera positions | 16 of 20 |
| Goal: runs with all six joints learned, recommended camera positions | 18 of 20 |
| Goal: runs with all six joints learned, random camera positions | 8 of 10 |

A run that has not ended after three hours counts as a run without a learned arm.

## Reproduce

Tag `exam-6-freeze` is the program as tested. One run is:

    NEURAL=models/locotrack WIDTH=1920 SOFT=1 \
      cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

Add `SECOND=60` for the second webcam. For the small webcam, use `WIDTH=1280` without `SOFT`. Each line of the runs file
holds these words in this order.
