# Scene trial, fifth final test

The program had to learn three robot arms from 30 new camera positions, in three backgrounds that were new to it
(2026-12-31). With a webcam of 1920 x 1080 pixels it **passed**, with one webcam and with two. With one webcam of 1280 x 720
pixels it did **not** pass, because it learned all six joints in 12 of 20 runs at recommended positions, and 16 were required.

**No joint that the program reported as learned was wrong, in all 90 runs.** In the [fourth final test](scene-trial-exam-4.md)
there was one.

A **joint** is a place where two parts of an arm move against each other, and its **axis** is the line it turns about.
A **recommended camera position** is near the one that worked in earlier tests: 20 degrees around the arm, 25 degrees
up, 2 arm lengths away.

## Result

Each row is one requirement. There are 20 runs at recommended positions and 10 at random positions for each kind of
webcam. The median is the typical value: half of the values are smaller. Tip error is the distance between the learned
and the true position of the arm's tip, as a share of the arm's length when stretched out.

| Requirement | Limit | One webcam, 1920 x 1080 | Two webcams, 1920 x 1080 | One webcam, 1280 x 720 |
|---|---|---|---|---|
| Joints reported as learned that are wrong by more than 5 degrees, all 30 runs | 0 | 0 | 0 | 0 |
| Median axis error, recommended positions | 0.5 degrees | 0.27 | 0.23 | 0.34 |
| Median tip error, recommended positions | 2% of arm length | 0.18% | 0.13% | 0.26% |
| Runs with all six joints learned, recommended positions | 16 of 20 | 17 of 20 | 19 of 20 | **12 of 20, not met** |
| Goal: the same | 18 of 20 | 17 of 20 | 19 of 20 | 12 of 20 |
| Goal: runs with all six joints learned, random positions | 8 of 10 | 7 of 10 | 6 of 10 | 4 of 10 |
| Time at recommended positions, median (longest) | no limit | 12 (30) minutes | 18 (35) minutes | 13 (32) minutes |

The times are for 4 processors of a server.

## Compared with the fourth final test

The camera positions and the backgrounds differ, so small differences between the two tests mean little.

| Recommended positions, all six joints learned | Fourth test | Fifth test |
|---|---|---|
| One webcam, 1920 x 1080 | 18 of 20 | 17 of 20 |
| Two webcams, 1920 x 1080 | 18 of 20 | 19 of 20 |
| One webcam, 1280 x 720 | 13 of 20 | 12 of 20 |

- **Two webcams can still be worse than one.** In runs 1115 and 1126, one webcam learned the whole arm, and two webcams missed
  two joints and one joint. In runs 1105, 1113 and 1116 it was the other way around.
- **One run did not end.** Run 1129 with two webcams (random position) was stopped after three hours and counts as failed. The longest
  other run took 38 minutes.

## Why arms stayed incomplete

- **The last joint.** In 16 of the 25 runs that did not learn the whole arm, only the last joint was missing. It turns
  about its own length, so its points move little, and on a smooth part they are hard to follow. In five of these 16 runs,
  all with the small arm SO-101, the program followed almost no point on the last part.
- **A check that was too strict.** The tested version refused a joint when all points of its part could have drifted
  together. In this test it refused 6 joints in 5 runs, and all 6 were right within 1.9 degrees. Nothing else was
  missing in these 5 arms. Four of them are runs with 1280 x 720 pixels at recommended positions: without this check, 16 of
  20 would have been complete. The next version counts only rough points as drifting. Calculated again from the same
  recordings, it refuses none of the 6 for this reason
  ([the check](../methods/checks.md#does-the-picture-show-enough-of-the-part)). The counts above stay those of the tested
  version, because this test cannot judge a rule that was made from its pictures.
- **Too far away.** Run 1129 with 1280 x 720 pixels learned nothing. The program said that the camera is too far away.

## Every run

Each row is one camera position. Runs 1101 to 1120 are at recommended positions, 1121 to 1130 at random ones. The numbers are
the joints learned (of 6) and the median axis error in degrees. "-" means that no joint was learned.

| Test run | Arm | Background | One webcam 1920: joints | Error | Two webcams 1920: joints | Error | One webcam 1280: joints | Error |
|---|---|---|---|---|---|---|---|---|
| 1101 | TM12 | workbench | 6 | 0.11 | 6 | 0.09 | 6 | 0.37 |
| 1102 | TM12 | window | 6 | 0.10 | 6 | 0.10 | 6 | 0.25 |
| 1103 | TM12 | lab | 6 | 0.11 | 6 | 0.05 | 5 | 0.04 |
| 1104 | TM12 | workbench | 6 | 0.39 | 6 | 0.26 | 6 | 0.46 |
| 1105 | TM12 | window | 5 | 0.07 | 6 | 0.10 | 4 | 0.09 |
| 1106 | TM12 | lab | 6 | 0.25 | 6 | 0.12 | 5 | 0.07 |
| 1107 | TM12 | workbench | 6 | 0.52 | 6 | 0.34 | 6 | 0.85 |
| 1108 | SO-101 | window | 6 | 0.25 | 6 | 0.32 | 6 | 0.27 |
| 1109 | SO-101 | lab | 6 | 0.28 | 6 | 0.13 | 6 | 0.15 |
| 1110 | SO-101 | workbench | 6 | 0.27 | 6 | 0.14 | 6 | 0.24 |
| 1111 | SO-101 | window | 6 | 0.33 | 6 | 0.13 | 5 | 0.25 |
| 1112 | SO-101 | lab | 6 | 0.30 | 6 | 0.20 | 6 | 0.35 |
| 1113 | SO-101 | workbench | 5 | 0.14 | 6 | 0.29 | 5 | 0.15 |
| 1114 | SO-101 | window | 6 | 0.18 | 6 | 0.26 | 6 | 0.34 |
| 1115 | CR10 | lab | 6 | 0.54 | 4 | 0.39 | 4 | 1.22 |
| 1116 | CR10 | workbench | 4 | 0.26 | 6 | 0.48 | 6 | 0.84 |
| 1117 | CR10 | window | 6 | 0.34 | 6 | 0.37 | 6 | 0.90 |
| 1118 | CR10 | lab | 6 | 0.32 | 6 | 0.45 | 6 | 0.37 |
| 1119 | CR10 | workbench | 6 | 0.43 | 6 | 0.18 | 5 | 0.43 |
| 1120 | CR10 | window | 6 | 0.53 | 6 | 0.56 | 5 | 0.77 |
| 1121 | TM12 | lab | 6 | 0.06 | 6 | 0.04 | 6 | 0.18 |
| 1122 | TM12 | workbench | 6 | 0.40 | 6 | 0.17 | 6 | 0.39 |
| 1123 | TM12 | window | 6 | 0.21 | 6 | 0.10 | 5 | 0.17 |
| 1124 | TM12 | lab | 6 | 0.08 | 6 | 0.05 | 6 | 0.12 |
| 1125 | SO-101 | workbench | 6 | 0.11 | 6 | 0.19 | 5 | 0.20 |
| 1126 | SO-101 | window | 6 | 0.22 | 5 | 0.13 | 5 | 0.35 |
| 1127 | SO-101 | lab | 5 | 0.40 | 5 | 0.22 | 5 | 0.43 |
| 1128 | CR10 | workbench | 3 | 1.67 | 5 | 0.65 | 3 | 1.32 |
| 1129 | CR10 | window | 4 | 0.84 | 0 | - | 0 | - |
| 1130 | CR10 | lab | 6 | 0.66 | 6 | 0.09 | 6 | 0.77 |

## Test rules (written on 2026-12-30, before any run)

- The program does not change during the test (tag `exam-5-freeze`). The test runs once, and every run is reported.
- A program drew the 30 camera positions at random, once. They are in `scene-trial-exam-5-runs.txt`. No arm has a
  camera position that it had in an earlier final test.
- Runs 1101 to 1120 are at recommended positions: 10 to 35 degrees around the arm, 20 to 35 degrees up, 1.7 to 2.2 arm
  lengths away, with a view of 50 to 65 degrees. Runs 1121 to 1130 are at random positions: any direction, 5 to 50
  degrees up, 1.3 to 2.9 arm lengths away, with a view of 45 to 75 degrees.
- Every position runs three times: with one webcam of 1920 x 1080 pixels, with two of them 60 degrees apart, and with
  one webcam of 1280 x 720 pixels.
- The arms and the faults of the webcams are those of the fourth final test.
- The backgrounds are new: a wooden workbench in front of a wall with tools, a window with blinds, and shelves of a laboratory. The program
  learns nothing in front of them before the test.

## Requirements to pass

They are the same as in the fourth final test. Each of the three kinds of runs is judged on its own.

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

Tag `exam-5-freeze` is the program as tested. One run is:

    NEURAL=models/locotrack WIDTH=1920 SOFT=1 \
      cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

Add `SECOND=60` for the second webcam. For the small webcam, use `WIDTH=1280` without `SOFT`. Each line of the runs file
holds these words in this order.
