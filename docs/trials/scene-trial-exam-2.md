# Scene trial, second final test

The program had to learn three robot arms from camera positions picked at random, in three backgrounds that were new
to it, with one webcam and with two. It passed (2026-12-29), but only just: from the recommended camera positions it
learned all six joints in 8 of 10 runs, exactly the number required.

No joint reported as learned was wrong by more than 5 degrees in any of the 40 runs. Learning took longer than the
target of 15 minutes.

A **joint** is a place where two parts of an arm move against each other, and its **axis** is the line it turns about.
A **recommended camera position** is near the one that worked in earlier tests: 20 degrees around the arm, 25 degrees
up, 2 arm lengths away.

## Result

Each row is one requirement. There are 10 runs at recommended positions and 10 at random positions, each done with one
webcam and with two. The median is the typical value: half of the values are smaller. Tip error is the distance
between the learned and the true position of the arm's tip, as a share of the arm's length when stretched out.

| Requirement | Limit | One webcam | Two webcams |
|---|---|---|---|
| Joints reported as learned that are wrong by more than 5 degrees, all 20 runs | 0 | 0 | 0 |
| Median axis error, recommended camera positions | 0.5 degrees | 0.25 | 0.23 |
| Median tip error, recommended camera positions | 2% of arm length | 0.28% | 0.22% |
| Runs with all six joints learned, recommended camera positions | 8 of 10 | 8 of 10 | 8 of 10 |

**One webcam is enough.** A second one did not make more arms complete, but its answers are a little more exact.

**Learning took too long.** Moving the arm, following spots, choosing positions and the last calculation took a
typical 18 minutes at recommended positions with one webcam (from 9 to 30), and 19 with two (from 11 to 44). Each run
had 4 processors of a server. The column `seconds` in the result files leaves out the arm's moves.
The times with two webcams are too short: the trial program subtracts the time to draw the simulated pictures, and it
subtracted too much when two webcams drew at the same time. This was found on 2026-12-30. The learned arms are not
affected.

- **The joints at the end of the arm are the hard ones.** At recommended positions, 3 of 60 joints stay not learned
  with one webcam and 3 with two, all among the last two joints.
- **Random camera positions** (test runs 611 to 620): all six joints in 5 of 10 runs with one webcam and in 6 with
  two.
- **A swaying curtain stopped three runs** (613 with two webcams, 619 with one and with two). The program took it for
  a camera that moves again and again. This was corrected after the test.
- At the recommended positions of the [first final test](scene-trial-exam.md), which were used to develop the program,
  this version learned all six joints in 6 of 10 runs with one webcam and in 7 with two. Over both sets that is 14 of
  20 and 15 of 20.

## Every run

Each row is one camera position. Runs 601 to 610 are at recommended positions, 611 to 620 at random ones. "-" means
that no joint was learned.

| Test run | Arm | Background | Joints learned (of 6), one webcam | Median axis error (degrees), one webcam | Joints learned (of 6), two webcams | Median axis error (degrees), two webcams |
|---|---|---|---|---|---|---|
| 601 | TM12 | curtain | 6 | 0.25 | 6 | 0.20 |
| 602 | TM12 | carpet | 6 | 1.03 | 6 | 0.44 |
| 603 | TM12 | posters | 5 | 0.21 | 6 | 0.10 |
| 604 | TM12 | curtain | 6 | 0.22 | 6 | 0.20 |
| 605 | SO-101 | carpet | 6 | 0.25 | 5 | 0.12 |
| 606 | SO-101 | posters | 6 | 0.17 | 6 | 0.18 |
| 607 | SO-101 | curtain | 6 | 0.19 | 6 | 0.26 |
| 608 | CR10 | carpet | 6 | 0.83 | 6 | 0.80 |
| 609 | CR10 | posters | 4 | 0.83 | 4 | 0.88 |
| 610 | CR10 | curtain | 6 | 1.20 | 6 | 0.83 |
| 611 | TM12 | carpet | 0 | - | 6 | 0.96 |
| 612 | TM12 | posters | 4 | 0.32 | 5 | 0.27 |
| 613 | TM12 | curtain | 6 | 0.65 | 0 | - |
| 614 | TM12 | carpet | 6 | 0.58 | 6 | 0.28 |
| 615 | SO-101 | posters | 5 | 0.14 | 6 | 0.34 |
| 616 | SO-101 | curtain | 5 | 0.25 | 5 | 0.25 |
| 617 | SO-101 | carpet | 6 | 0.23 | 6 | 0.42 |
| 618 | CR10 | posters | 6 | 0.68 | 6 | 0.60 |
| 619 | CR10 | curtain | 0 | - | 0 | - |
| 620 | CR10 | carpet | 6 | 0.71 | 6 | 1.21 |

## Test rules (written on 2026-12-29, before any run)

The [first final test](scene-trial-exam.md) did not pass: it learned all six joints in only 3 of 10 runs at
recommended positions. This test adds runs with two webcams.

- The program did not change during the test (tag `exam-2-freeze`). The test ran once.
- A program drew the 20 camera positions at random, once. They are in `scene-trial-exam-2-runs.txt`.
- Every position runs twice: with one webcam, and with a second webcam of the same kind turned 60 degrees around the
  arm, with random faults of its own.
- The arms, the split into recommended and random positions and the webcam faults are those of the first final test.
- The backgrounds were new: a curtain that sways in a draft, a speckled carpet, and posters with print on the wall
  behind a wooden table. Nobody had run the program on them.
- The TM12 arm was no longer new to the program, because the runs of the first final test were used to develop it.

## Requirements to pass

Each set of webcams is judged on its own.

- No joint is reported as learned when it is wrong by more than 5 degrees: all 20 runs.
- Median axis error at most 0.5 degrees, over all runs at recommended positions.
- Median tip error at most 2% of the arm's length, over all runs at recommended positions.
- All six joints learned in at least 8 of the 10 runs at recommended positions.

If one webcam passes, one is the minimum. If only two pass, two are the minimum. If neither passes, the result is
reported as it is.

## After the test: the curtain

These runs do not count for the test. The program now decides that the camera did not move when a quarter of the
reference spots in the background stand exactly where they stood. Spots that keep moving while the arm rests are on
something that moves by itself, and do not count. A camera that is really bumped is still noticed.

Each row is one of the three stopped runs.

| Test run | Webcams | Joints learned in the test | Joints learned after the change | Median axis error after the change (degrees) |
|---|---|---|---|---|
| 613 | 2 | 0 (stopped) | 6 | 0.49 |
| 619 | 1 | 0 (stopped) | 0, and it says why | - |
| 619 | 2 | 0 (stopped) | 5 | 0.45 |

## The last joints

The limit is the spot follower: on smooth plastic it is wrong by 5 to 9 pixels once a surface has turned by more than
45 degrees, and only wide turns show the axis of a small last part well. Six other ideas for these joints were tried,
and none made clearly more arms complete. One of them, the same number of spots on each part, was kept because it does
no harm.

The program asks for a sticker or a few pen marks on the last part. With stickers, more arms were complete in the
[earlier tests](scene-trial-findings.md#stickers-and-a-gripper).

## Reproduce

Tag `exam-2-freeze` is the program as tested; tag `exam-2-passed` is the recorded result. The camera positions are in
`scene-trial-exam-2-runs.txt` and every run is one line in `scene-trial-exam-2-results.csv`. One run is:

    NEURAL=models/locotrack \
      cargo run --release -p learner --example scene_trial -- <arm> <scene> <direction> <height> <distance> <view> <seed>

Add `SECOND=60` for the second webcam. Each line of the runs file holds these words in this order. The check that a
bumped camera is noticed is `crates/learner/tests/bumped_camera.rs`; the new rules are in
`crates/vision/src/steady.rs`.
