# Scene trial, third final test

The program had to learn three robot arms from 30 new camera positions, in three backgrounds that were new to it. With one
webcam it did **not** pass (2026-12-30): it learned all six joints in 15 of 20 runs at recommended positions, and 16 were
required. With two webcams it learned them in 18 of 19 runs, and one run has not ended yet.

No joint reported as learned was wrong by more than 5 degrees in any of the 89 runs that have ended.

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
| Median axis error, recommended positions | 0.5 degrees | 0.29 | 0.19 | 0.36 |
| Median tip error, recommended positions | 2% of arm length | 0.24% | 0.19% | 0.32% |
| Runs with all six joints learned, recommended positions | 16 of 20 | **15 of 20, not met** | 18 of 19 | **13 of 20, not met** |
| Goal: the same | 18 of 20 | 15 of 20 | 18 of 19 | 13 of 20 |
| Goal: runs with all six joints learned, random positions | 8 of 10 | 7 of 10 | 6 of 10 | 5 of 10 |

**Long runs with two webcams.** Run 702 calculated for more than 6 hours and then learned no joint. Run 714 still
calculates, so it will probably fail too. A run that finds no sure answer takes the longest.

**Time.** Learning took a typical 8 minutes at recommended positions with one webcam of 1920 x 1080 pixels (from 8 to
46), and 13 with 1280 x 720 pixels (from 8 to 35). Each run had 4 processors of a server. The times with two webcams
were not measured correctly and are left out.

## Why arms stayed incomplete

The runs showed faults that did not appear in earlier tests:

- **Points beside the arm.** The program selects the points that it follows at the start. In some runs, up to half of them were not
  on the arm but on a pattern behind its outline, or on the ground under its shadow.
- **Limits in pixels.** Autofocus makes the picture a little larger and smaller. In a larger picture, the same change moves
  everything by more pixels. The program then took the background for the arm, or a webcam that stood still for one that was
  moved.
- **One half without data.** The program checks its answer with halves of its data. After it took a webcam for moved, one half could be
  without any data about the last joints, and right joints counted as not learned.

These faults are corrected in the version that takes the [fourth final test](scene-trial-exam-4.md).

## Every run

Each row is one camera position. Runs 701 to 720 are at recommended positions, 721 to 730 at random ones. The numbers are
the joints learned (of 6) and the median axis error in degrees. "-" means that no joint was learned.

| Test run | Arm | Background | One webcam 1920: joints | Error | Two webcams 1920: joints | Error | One webcam 1280: joints | Error |
|---|---|---|---|---|---|---|---|---|
| 701 | TM12 | workshop | 6 | 0.17 | 6 | 0.15 | 6 | 0.64 |
| 702 | TM12 | windows | 0 | - | 0 | - | 5 | 0.23 |
| 703 | TM12 | wallpaper | 6 | 0.09 | 6 | 0.09 | 6 | 0.21 |
| 704 | TM12 | workshop | 4 | 0.05 | 6 | 0.11 | 6 | 0.36 |
| 705 | TM12 | windows | 6 | 0.53 | 6 | 0.13 | 5 | 0.08 |
| 706 | TM12 | wallpaper | 6 | 0.20 | 6 | 0.16 | 6 | 0.45 |
| 707 | TM12 | workshop | 6 | 0.22 | 6 | 0.11 | 6 | 0.34 |
| 708 | SO-101 | windows | 6 | 0.21 | 6 | 0.13 | 6 | 0.20 |
| 709 | SO-101 | wallpaper | 0 | - | 6 | 0.35 | 0 | - |
| 710 | SO-101 | workshop | 6 | 0.14 | 6 | 0.23 | 6 | 0.30 |
| 711 | SO-101 | windows | 6 | 0.30 | 6 | 0.17 | 6 | 0.28 |
| 712 | SO-101 | wallpaper | 6 | 0.54 | 6 | 0.13 | 6 | 0.34 |
| 713 | SO-101 | workshop | 6 | 0.27 | 6 | 0.21 | 6 | 0.27 |
| 714 | CR10 | windows | 4 | 1.16 | not ended | - | 5 | 0.60 |
| 715 | CR10 | wallpaper | 6 | 0.37 | 6 | 0.38 | 6 | 0.45 |
| 716 | CR10 | workshop | 6 | 0.49 | 6 | 0.46 | 5 | 0.50 |
| 717 | CR10 | windows | 6 | 0.27 | 6 | 0.39 | 6 | 0.54 |
| 718 | CR10 | wallpaper | 4 | 1.08 | 6 | 0.56 | 4 | 0.98 |
| 719 | CR10 | workshop | 6 | 0.51 | 6 | 0.57 | 6 | 0.61 |
| 720 | CR10 | windows | 6 | 0.58 | 6 | 0.48 | 4 | 0.66 |
| 721 | TM12 | wallpaper | 6 | 0.08 | 6 | 0.10 | 6 | 0.14 |
| 722 | TM12 | workshop | 6 | 0.36 | 6 | 0.17 | 6 | 0.32 |
| 723 | TM12 | windows | 6 | 0.16 | 6 | 0.08 | 6 | 0.18 |
| 724 | TM12 | wallpaper | 6 | 0.51 | 6 | 0.46 | 0 | - |
| 725 | SO-101 | workshop | 4 | 0.57 | 5 | 0.31 | 5 | 0.57 |
| 726 | SO-101 | windows | 6 | 0.75 | 6 | 0.24 | 6 | 1.24 |
| 727 | SO-101 | wallpaper | 5 | 0.22 | 5 | 0.19 | 5 | 0.33 |
| 728 | CR10 | workshop | 6 | 1.71 | 0 | - | 4 | 2.94 |
| 729 | CR10 | windows | 3 | 1.91 | 5 | 0.27 | 4 | 1.45 |
| 730 | CR10 | wallpaper | 6 | 0.40 | 6 | 0.34 | 6 | 0.27 |

**Repeated runs.** 8 runs with two webcams were repeated once with the same program and the same numbers: 702, 705, 708, 711, 717, 723, 727, 729. The
first time, the trial program stopped with a fault of its own after learning, before it wrote the result: it subtracted the time
to draw the pictures twice. The fault was in the measurement of the time and not in the program under test. Their time was not
measured again.

## Test rules (written on 2026-12-30, before any run)

- The program does not change during the test (tag `exam-3-freeze`). The test runs once, and every run is reported.
- A program drew the 30 camera positions at random, once. They are in `scene-trial-exam-3-runs.txt`. No arm has a
  camera position that it had in an earlier final test.
- Runs 701 to 720 are at recommended positions, 721 to 730 at random ones. Both are drawn from the same ranges as in the
  [first final test](scene-trial-exam.md).
- Every position runs three times: with one webcam that gives pictures of 1920 x 1080 pixels, with a second webcam of the
  same kind turned 60 degrees around the arm, and with one webcam that gives 1280 x 720 pixels as in the earlier tests.
  Each webcam has random faults of its own.
- The three arms are the TM12, the SO-101 and the CR10. The faults of the 1280 x 720 webcam are those of the earlier
  final tests. The 1920 x 1080 webcam has the same lens and light on smaller pixels, so its pictures have 1.5 times as
  much blur in pixels and 1.5 times as much noise in each pixel.
- The backgrounds are new: a wall with tools behind a cutting mat, windows with leaves that move in the wind behind a
  stone table, and wallpaper that repeats one flower behind a striped cloth. The program learns nothing in front of them
  before the test.

## Requirements to pass

Each of the three kinds of runs is judged on its own. The first four limits are those of the second final test. The
last two are the goals for the present version.

| Requirement | Limit |
|---|---|
| Joints reported as learned that are wrong by more than 5 degrees, all 30 runs | 0 |
| Median axis error, recommended camera positions | 0.5 degrees |
| Median tip error, recommended camera positions | 2% of arm length |
| Runs with all six joints learned, recommended camera positions | 16 of 20 |
| Goal: runs with all six joints learned, recommended camera positions | 18 of 20 |
| Goal: runs with all six joints learned, random camera positions | 8 of 10 |

## Reproduce

Tag `exam-3-freeze` is the program as tested. The camera positions are in `scene-trial-exam-3-runs.txt`, and every run is
one line in `scene-trial-exam-3-results.csv`. One run is:

    NEURAL=models/locotrack WIDTH=1920 SOFT=1 \
      cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

Add `SECOND=60` for the second webcam. For the small webcam, use `WIDTH=1280` without `SOFT`. Each line of the runs file
holds these words in this order.
