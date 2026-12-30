# Scene trial, fourth final test

The program had to learn three robot arms from 30 new camera positions, in three backgrounds that were new to it
(2026-12-30). With a webcam of 1920 x 1080 pixels it **passed**, with one webcam and with two. With one webcam of 1280 x 720
pixels it did **not** pass, for two reasons:

- It learned all six joints in 13 of 20 runs at recommended positions, and 16 were required.
- In one run, a joint that was reported as learned was wrong by 5.94 degrees. The limit is 5 degrees. The second
  and the third final test had no such joint.

A **joint** is a place where two parts of an arm move against each other, and its **axis** is the line it turns about.
A **recommended camera position** is near the one that worked in earlier tests: 20 degrees around the arm, 25 degrees
up, 2 arm lengths away.

## Result

Each row is one requirement. There are 20 runs at recommended positions and 10 at random positions for each kind of
webcam. The median is the typical value: half of the values are smaller. Tip error is the distance between the learned
and the true position of the arm's tip, as a share of the arm's length when stretched out.

| Requirement | Limit | One webcam, 1920 x 1080 | Two webcams, 1920 x 1080 | One webcam, 1280 x 720 |
|---|---|---|---|---|
| Joints reported as learned that are wrong by more than 5 degrees, all 30 runs | 0 | 0 | 0 | 1 |
| Median axis error, recommended positions | 0.5 degrees | 0.24 | 0.20 | 0.25 |
| Median tip error, recommended positions | 2% of arm length | 0.17% | 0.15% | 0.29% |
| Runs with all six joints learned, recommended positions | 16 of 20 | 18 of 20 | 18 of 20 | **13 of 20, not met** |
| Goal: the same | 18 of 20 | 18 of 20 | 18 of 20 | 13 of 20 |
| Goal: runs with all six joints learned, random positions | 8 of 10 | 8 of 10 | 9 of 10 | 5 of 10 |

**Time.** Learning took a typical 10 minutes at recommended positions with one webcam of 1920 x 1080 pixels (from 8 to
34), and 12 with 1280 x 720 pixels (from 8 to 41). Each run had 4 processors of a server. With two
webcams it took 13 minutes (from 10 to 96).

## The wrong joint

It happened in run 923: one webcam of 1280 x 720 pixels at a random position, 2.9 arm lengths away, with a wide view of 70 degrees. The
arm was small in the picture: the points that joint 5 moves were typically 17.5 pixels from its axis. When all points of such a small part slip together by one pixel, the
axis turns by 3.3 degrees. The program checks its answer with halves of its data, but a common slip turns both halves the same way. They agreed
within 1.75 degrees, so the check did not see the error. The same position with 1920 x 1080 pixels gave six right joints.

The next version of the program does not accept a joint whose part is so small in the picture. This test cannot judge that rule, because
the rule comes from its pictures.

## Why arms stayed incomplete

The program reports a joint as unknown when the halves of its data do not agree within 3 degrees, or when a joint before
it in the arm is unknown. So one unsure first joint makes the whole arm unknown. That happened in runs 910, 911 and 927 with one webcam of 1920 x 1080
pixels, all with the small arm SO-101. With 1280 x 720 pixels, the usual case was the last joint of a large arm.
Two webcams learned all six joints in these three runs.

In runs 912 and 916 it was the other way around: one webcam learned the whole arm in 11 and 12 minutes, and two webcams learned
nothing in 78 and 96 minutes. In run 916, the second webcam alone learned a wrong machine. The program joined it with the right answer
of the first webcam, and the result was wrong. It then moved and calculated much longer, because the joints stayed in doubt.

## Every run

Each row is one camera position. Runs 901 to 920 are at recommended positions, 921 to 930 at random ones. The numbers are
the joints learned (of 6) and the median axis error in degrees. "-" means that no joint was learned.

| Test run | Arm | Background | One webcam 1920: joints | Error | Two webcams 1920: joints | Error | One webcam 1280: joints | Error |
|---|---|---|---|---|---|---|---|---|
| 901 | TM12 | bookshelf | 6 | 0.16 | 6 | 0.20 | 5 | 0.17 |
| 902 | TM12 | kitchen | 6 | 0.03 | 6 | 0.04 | 6 | 0.09 |
| 903 | TM12 | plants | 6 | 0.28 | 6 | 0.12 | 5 | 0.07 |
| 904 | TM12 | bookshelf | 6 | 0.45 | 6 | 0.20 | 6 | 0.38 |
| 905 | TM12 | kitchen | 6 | 0.38 | 6 | 0.14 | 6 | 0.47 |
| 906 | TM12 | plants | 6 | 0.16 | 6 | 0.13 | 5 | 0.10 |
| 907 | TM12 | bookshelf | 6 | 0.18 | 6 | 0.08 | 6 | 0.20 |
| 908 | SO-101 | kitchen | 6 | 0.17 | 6 | 0.12 | 6 | 0.19 |
| 909 | SO-101 | plants | 6 | 0.27 | 6 | 0.22 | 6 | 0.42 |
| 910 | SO-101 | bookshelf | 0 | - | 6 | 0.22 | 0 | - |
| 911 | SO-101 | kitchen | 0 | - | 6 | 0.68 | 0 | - |
| 912 | SO-101 | plants | 6 | 0.18 | 0 | - | 6 | 0.24 |
| 913 | SO-101 | bookshelf | 6 | 0.14 | 6 | 0.09 | 6 | 0.18 |
| 914 | CR10 | kitchen | 6 | 0.22 | 6 | 0.24 | 6 | 0.32 |
| 915 | CR10 | plants | 6 | 0.51 | 6 | 0.44 | 6 | 0.65 |
| 916 | CR10 | bookshelf | 6 | 0.74 | 0 | - | 0 | - |
| 917 | CR10 | kitchen | 6 | 0.26 | 6 | 0.25 | 4 | 0.60 |
| 918 | CR10 | plants | 6 | 0.35 | 6 | 0.32 | 6 | 0.73 |
| 919 | CR10 | bookshelf | 6 | 0.43 | 6 | 0.30 | 6 | 0.90 |
| 920 | CR10 | kitchen | 6 | 0.21 | 6 | 0.16 | 6 | 0.25 |
| 921 | TM12 | bookshelf | 6 | 0.17 | 6 | 0.07 | 6 | 0.11 |
| 922 | TM12 | kitchen | 6 | 0.16 | 6 | 0.18 | 6 | 0.17 |
| 923 | TM12 | plants | 6 | 0.72 | 6 | 0.49 | 5 | 0.39 |
| 924 | TM12 | bookshelf | 6 | 0.31 | 6 | 0.06 | 4 | 0.62 |
| 925 | SO-101 | kitchen | 6 | 0.14 | 6 | 0.11 | 6 | 0.15 |
| 926 | SO-101 | plants | 6 | 0.65 | 6 | 0.30 | 6 | 0.60 |
| 927 | SO-101 | bookshelf | 0 | - | 6 | 0.70 | 5 | 0.64 |
| 928 | CR10 | kitchen | 5 | 1.39 | 5 | 0.25 | 5 | 0.93 |
| 929 | CR10 | plants | 6 | 0.54 | 6 | 0.43 | 6 | 0.68 |
| 930 | CR10 | bookshelf | 6 | 0.39 | 6 | 0.32 | 0 | - |

## Test rules (written on 2026-12-30, before any run)

- The program does not change during the test (tag `exam-4-freeze`). The test runs once, and every run is reported.
- A program drew the 30 camera positions at random, once. They are in `scene-trial-exam-4-runs.txt`. No arm has a
  camera position that it had in an earlier final test.
- Runs 901 to 920 are at recommended positions: 10 to 35 degrees around the arm, 20 to 35 degrees up, 1.7 to 2.2 arm
  lengths away, with a view of 50 to 65 degrees. Runs 921 to 930 are at random positions: any direction, 5 to 50 degrees
  up, 1.3 to 2.9 arm lengths away, with a view of 45 to 75 degrees.
- Every position runs three times, with the same three kinds of webcams as in the third final test: one webcam of
  1920 x 1080 pixels, two of them 60 degrees apart, and one webcam of 1280 x 720 pixels.
- The arms and the faults of the webcams are those of the third final test.
- The backgrounds are new: bookshelves behind a parquet table, a tiled kitchen wall behind a speckled countertop, and a
  pinboard with plants whose leaves sway behind a checked cloth. The program learns nothing in front of them before the
  test.

## Requirements to pass

They are the same as in the third final test. Each of the three kinds of runs is judged on its own.

| Requirement | Limit |
|---|---|
| Joints reported as learned that are wrong by more than 5 degrees, all 30 runs | 0 |
| Median axis error, recommended camera positions | 0.5 degrees |
| Median tip error, recommended camera positions | 2% of arm length |
| Runs with all six joints learned, recommended camera positions | 16 of 20 |
| Goal: runs with all six joints learned, recommended camera positions | 18 of 20 |
| Goal: runs with all six joints learned, random camera positions | 8 of 10 |

## Reproduce

Tag `exam-4-freeze` is the program as tested. The camera positions are in `scene-trial-exam-4-runs.txt`, and every run is
one line in `scene-trial-exam-4-results.csv`. One run is:

    NEURAL=models/locotrack WIDTH=1920 SOFT=1 \
      cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

Add `SECOND=60` for the second webcam. For the small webcam, use `WIDTH=1280` without `SOFT`. Each line of the runs file
holds these words in this order.

## Reproduce

Tag `exam-4-freeze` is the program as tested. The camera positions are in `scene-trial-exam-4-runs.txt`, and every run is
one line in `scene-trial-exam-4-results.csv`. One run is:

    NEURAL=models/locotrack WIDTH=1920 SOFT=1 \
      cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

Add `SECOND=60` for the second webcam. For the small webcam, use `WIDTH=1280` without `SOFT`. Each line of the runs file
holds these words in this order.

## Reproduce

Tag `exam-4-freeze` is the program as tested. The camera positions are in `scene-trial-exam-4-runs.txt`, and every run is
one line in `scene-trial-exam-4-results.csv`. One run is:

    NEURAL=models/locotrack WIDTH=1920 SOFT=1 \
      cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

Add `SECOND=60` for the second webcam. For the small webcam, use `WIDTH=1280` without `SOFT`. Each line of the runs file
holds these words in this order.

## Reproduce

Tag `exam-4-freeze` is the program as tested. The camera positions are in `scene-trial-exam-4-runs.txt`, and every run is
one line in `scene-trial-exam-4-results.csv`. One run is:

    NEURAL=models/locotrack WIDTH=1920 SOFT=1 \
      cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

Add `SECOND=60` for the second webcam. For the small webcam, use `WIDTH=1280` without `SOFT`. Each line of the runs file
holds these words in this order.
