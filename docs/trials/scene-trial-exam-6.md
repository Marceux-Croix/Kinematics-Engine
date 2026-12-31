# Scene trial, sixth final test

The program had to learn three robot arms from 30 new camera positions, in 15 busy backgrounds (2026-12-31).

- **Two webcams of 1920 x 1080 pixels passed.** The program learned the whole arm in all 20 runs at recommended
  positions, and no joint was wrong in all 30 runs.
- **One webcam of 1920 x 1080 pixels did not pass.** It reached the required 16 of 20 whole arms, but in one run at a
  random position the program reported a joint as learned that is wrong by 16 degrees. No wrong joint is allowed.
- **One webcam of 1280 x 720 pixels did not pass.** It learned the whole arm in 11 of 20 runs at recommended positions,
  and 16 were required. No joint was wrong.

A **joint** is a place where two parts of an arm move against each other, and its **axis** is the line it turns about.
A **recommended camera position** is near the one that worked in earlier tests: 20 degrees around the arm, 25 degrees
up, 2 arm lengths away.

## Result

Each row is one requirement. There are 20 runs at recommended positions and 10 at random positions for each kind of
webcam. The median is the typical value: half of the values are smaller. Tip error is the distance between the learned
and the true position of the arm's tip, as a share of the arm's length when stretched out.

| Requirement | Limit | One webcam, 1920 x 1080 | Two webcams, 1920 x 1080 | One webcam, 1280 x 720 |
|---|---|---|---|---|
| Joints reported as learned that are wrong by more than 5 degrees, all 30 runs | 0 | **1, not met** | 0 | 0 |
| Median axis error, recommended positions | 0.5 degrees | 0.19 | 0.15 | 0.27 |
| Median tip error, recommended positions | 2% of arm length | 0.16% | 0.12% | 0.20% |
| Runs with all six joints learned, recommended positions | 16 of 20 | 16 of 20 | 20 of 20 | **11 of 20, not met** |
| Goal: the same | 18 of 20 | 16 of 20 | 20 of 20 | 11 of 20 |
| Goal: runs with all six joints learned, random positions | 8 of 10 | 4 of 10 | 8 of 10 | 3 of 10 |
| Time at recommended positions, median (longest) | no limit | 12 (40) minutes | 17 (43) minutes | 12 (40) minutes |

The times are for 4 processors of a server.

## Compared with the earlier final tests

The camera positions and the backgrounds differ, so small differences between the tests mean little.

| Recommended positions, all six joints learned | Fourth test | Fifth test | Sixth test |
|---|---|---|---|
| One webcam, 1920 x 1080 | 18 of 20 | 17 of 20 | 16 of 20 |
| Two webcams, 1920 x 1080 | 18 of 20 | 19 of 20 | 20 of 20 |
| One webcam, 1280 x 720 | 13 of 20 | 12 of 20 | 11 of 20 |

The changes since the fifth test helped with two webcams. They did not help with one.

## The wrong joint

Run 1330 with one webcam of 1920 x 1080 pixels states a wrong axis for joint 2 of the CR10: it is off by 16.2 degrees.
The webcam stood at a random position, 90 degrees around the arm and only 5 degrees above it. The last joint of the same
run was off by 51 degrees, and the program said correctly that it had not learned it. With two webcams at the same
position, the program learned all six joints rightly.

The cause was the order of the first two joints: the program took them in the wrong order. This is corrected since.
Calculated again from the same recording, joint 2 is right within 0.6 degrees, and no joint is wrong. The counts on this
page stay those of the tested version.

## Why arms stayed incomplete

- **One webcam and a joint near the end.** 26 of the 60 runs with one webcam did not learn the whole arm. In 14 of them
  only one joint was missing, and in 9 two joints.
- **Too little to follow.** In most of these runs the program says that the surface is too plain. The parts near the end
  of the arm are small and smooth, and they move few pixels.
- **One arm was refused as a whole.** In run 1320 with one webcam of 1920 x 1080 pixels, the program reported no joint as
  learned, although all six axes were right within 2 degrees.
- **One run crashed.** In run 1326 with 1280 x 720 pixels, the program ended with an error: it took the webcam for
  moved, started new points, and went on with an answer that did not know them. The run counts as failed. The fault is
  corrected since.
- **One run could not be judged.** In run 1321 with 1280 x 720 pixels, the program took the webcam for moved while it
  learned. The test program cannot compare such a result, so the run counts as failed.
- **The hard backgrounds.** Both incomplete runs with two webcams are in front of the patterned wallpaper, at random
  positions.

## Every run

Each row is one camera position. Runs 1301 to 1320 are at recommended positions, 1321 to 1330 at random ones. The numbers are
the joints learned (of 6) and the median axis error in degrees. "-" means that no joint was learned.

| Test run | Arm | Background | One webcam 1920: joints | Error | Two webcams 1920: joints | Error | One webcam 1280: joints | Error |
|---|---|---|---|---|---|---|---|---|
| 1301 | TM12 | plants | 6 | 0.18 | 6 | 0.07 | 6 | 0.37 |
| 1302 | SO-101 | screens | 6 | 0.14 | 6 | 0.06 | 6 | 0.13 |
| 1303 | CR10 | posters | 6 | 0.34 | 6 | 0.41 | 4 | 0.38 |
| 1304 | TM12 | kitchen | 6 | 0.40 | 6 | 0.14 | 5 | 0.26 |
| 1305 | SO-101 | brick | 6 | 0.14 | 6 | 0.10 | 5 | 0.12 |
| 1306 | CR10 | workshop | 6 | 0.49 | 6 | 0.26 | 4 | 0.30 |
| 1307 | TM12 | plants | 6 | 0.36 | 6 | 0.14 | 5 | 0.06 |
| 1308 | SO-101 | lab | 6 | 0.18 | 6 | 0.15 | 5 | 0.26 |
| 1309 | CR10 | window | 5 | 0.83 | 6 | 0.49 | 5 | 0.53 |
| 1310 | TM12 | tiles | 6 | 0.05 | 6 | 0.04 | 6 | 0.17 |
| 1311 | SO-101 | carpet | 6 | 0.05 | 6 | 0.11 | 6 | 0.13 |
| 1312 | CR10 | workbench | 4 | 1.19 | 6 | 0.71 | 4 | 1.07 |
| 1313 | TM12 | workshop | 6 | 0.03 | 6 | 0.02 | 6 | 0.06 |
| 1314 | SO-101 | posters | 6 | 0.16 | 6 | 0.18 | 6 | 0.23 |
| 1315 | CR10 | screens | 6 | 0.19 | 6 | 0.14 | 6 | 0.28 |
| 1316 | TM12 | bookshelf | 6 | 0.40 | 6 | 0.19 | 6 | 0.51 |
| 1317 | SO-101 | curtain | 6 | 0.13 | 6 | 0.17 | 6 | 0.14 |
| 1318 | CR10 | carpet | 4 | 0.37 | 6 | 0.20 | 5 | 0.49 |
| 1319 | TM12 | windows | 6 | 0.19 | 6 | 0.10 | 6 | 0.36 |
| 1320 | SO-101 | bookshelf | 0 | - | 6 | 0.48 | 6 | 0.37 |
| 1321 | CR10 | curtain | 4 | 0.43 | 6 | 0.39 | 0 | - |
| 1322 | TM12 | tiles | 4 | 0.20 | 6 | 0.21 | 4 | 0.36 |
| 1323 | SO-101 | workbench | 5 | 0.25 | 6 | 0.40 | 5 | 0.36 |
| 1324 | CR10 | lab | 6 | 0.19 | 6 | 0.14 | 6 | 0.28 |
| 1325 | TM12 | brick | 6 | 0.53 | 6 | 0.07 | 6 | 0.46 |
| 1326 | SO-101 | windows | 6 | 0.58 | 6 | 0.26 | 0 | - |
| 1327 | CR10 | wallpaper | 5 | 0.92 | 5 | 0.80 | 5 | 1.02 |
| 1328 | TM12 | window | 6 | 0.18 | 6 | 0.13 | 6 | 0.10 |
| 1329 | SO-101 | wallpaper | 5 | 0.13 | 5 | 0.16 | 5 | 0.09 |
| 1330 | CR10 | kitchen | 5 | 1.39 | 6 | 0.33 | 4 | 1.73 |

## Test rules (written on 2026-12-31, before any run)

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
