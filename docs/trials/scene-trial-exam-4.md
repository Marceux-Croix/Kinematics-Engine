# Scene trial, fourth final test

This page fixes the rules of the fourth final test. They were written on 2026-12-30, before any run. The results follow
when the test is complete.

The [third final test](scene-trial-exam-3.md) did not pass with one webcam. It showed faults in how the program selects
its points and in how it checks its answer. These were corrected with the pictures of that test, so the test cannot be
used again. This test has new positions and new backgrounds.

A **joint** is a place where two parts of an arm move against each other, and its **axis** is the line it turns about.
A **recommended camera position** is near the one that worked in earlier tests: 20 degrees around the arm, 25 degrees
up, 2 arm lengths away.

## Test rules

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
