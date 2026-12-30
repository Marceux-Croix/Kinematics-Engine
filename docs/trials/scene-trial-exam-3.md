# Scene trial, third final test

This page fixes the rules of the third final test. They were written on 2026-12-30, before any run. The results follow
when the test is complete.

The [second final test](scene-trial-exam-2.md) passed with exactly the number of complete arms required: 8 of 10. That
is too few for daily use, and ten runs are too few to measure a small change. This test has twice as many runs at
recommended camera positions, new positions and three new backgrounds.

A **joint** is a place where two parts of an arm move against each other, and its **axis** is the line it turns about.
A **recommended camera position** is near the one that worked in earlier tests: 20 degrees around the arm, 25 degrees
up, 2 arm lengths away.

## Test rules

- The program does not change during the test (tag `exam-3-freeze`). The test runs once, and every run is reported.
- A program drew the 30 camera positions at random, once. They are in `scene-trial-exam-3-runs.txt`. No arm has a
  camera position that it had in an earlier final test.
- Runs 701 to 720 are at recommended positions, 721 to 730 at random ones. Both are drawn from the same ranges as in the
  [first final test](scene-trial-exam.md).
- Every position runs twice: with one webcam, and with a second webcam of the same kind turned 60 degrees around the
  arm, with random faults of its own.
- The three arms are the TM12, the SO-101 and the CR10. The webcam faults are those of the earlier final tests.
- The backgrounds are new: a wall with tools behind a cutting mat, windows with leaves that move in the wind behind a
  stone table, and wallpaper that repeats one flower behind a striped cloth. The program learns nothing in front of them
  before the test.

## Requirements to pass

Each set of webcams is judged on its own. The first four limits are those of the second final test. The last two are
the goals for the present version.

| Requirement | Limit |
|---|---|
| Joints reported as learned that are wrong by more than 5 degrees, all 30 runs | 0 |
| Median axis error, recommended camera positions | 0.5 degrees |
| Median tip error, recommended camera positions | 2% of arm length |
| Runs with all six joints learned, recommended camera positions | 16 of 20 |
| Goal: runs with all six joints learned, recommended camera positions | 18 of 20 |
| Goal: runs with all six joints learned, random camera positions | 8 of 10 |
