# Fourth test of a robot hand

**The test passed** (2026-12-31). In all ten runs, the program learned at least 12 of the 16 joints, no joint was wrong, and
each fingertip that it found was right within 3.5 mm (limit: 5 mm). The three tests before it had failed.

![Runs that met every limit: first test 6 of 10, second test 6 of 10, third test 7 of 10, fourth test 10 of 10](../images/chart-hand.svg)

## Result

Each row is one run. The hand has 16 joints. "Wrong" joints were reported as learned and are off by more than 5 degrees.

| Run | Joints learned | Not learned | Wrong | Fingertips found | Fingertip error, median | Fingertip error, worst | Time |
|---|---|---|---|---|---|---|---|
| 1601 | 16 | 0 | 0 | 4 of 4 | 0.99 mm | 3.42 mm | 73 minutes |
| 1602 | 15 | 0 | 0 | 4 of 4 | 0.50 mm | 1.80 mm | 77 minutes |
| 1603 | 16 | 0 | 0 | 4 of 4 | 0.64 mm | 2.40 mm | 41 minutes |
| 1604 | 16 | 0 | 0 | 4 of 4 | 0.34 mm | 1.02 mm | 61 minutes |
| 1605 | 14 | 0 | 0 | 4 of 4 | 0.62 mm | 2.30 mm | 74 minutes |
| 1606 | 13 | 3 | 0 | 3 of 4 | 0.83 mm | 3.01 mm | 98 minutes |
| 1607 | 14 | 1 | 0 | 3 of 4 | 0.57 mm | 1.44 mm | 81 minutes |
| 1608 | 12 | 4 | 0 | 3 of 4 | 0.49 mm | 1.99 mm | 99 minutes |
| 1609 | 16 | 0 | 0 | 4 of 4 | 0.50 mm | 1.63 mm | 105 minutes |
| 1610 | 16 | 0 | 0 | 4 of 4 | 0.34 mm | 1.19 mm | 94 minutes |

When joints and their not learned ones do not add up to 16, the program followed no spot on the missing part, so it could
not be compared.

| Requirement | Limit | Result |
|---|---|---|
| Joints reported as learned that are wrong, all ten runs | 0 | 0, met |
| Joints learned, in every run | at least 12 of 16 | 12 to 16, met |
| Largest error of each fingertip, in every run | 5 mm | 3.42 mm, met |

What the test does not show:

- **Three hands are not complete.** In runs 1606, 1607 and 1608, one of the four fingertips was not found, so its error is not known. The
  program says so: the joints of this finger count as not learned. The rules ask for 12 joints and not for all four fingers.
- **It takes long.** A run took 41 to 105 minutes on 4 processors of a server, 79 minutes in the middle. The program learned faster
  than in the [third test](hand-test-3.md), where the longest run was stopped after 4 hours.
- **It is a simulation.** The hand has the shape of a real one, and the webcams have the faults of cheap ones. No real hand has been
  learned yet.

All four hand tests are in `hand-tests-results.csv`.

## Why there was a fourth test

In the [third test](hand-test-3.md), no joint was wrong, but 3 of 10 runs missed a limit. In one of them, the program
learned nothing, because it calculated a wrong lens. Three things are new since then
([method](../methods/calculation.md#several-cameras)):

- The lens stays at a usual value until the two webcams are joined and the order of the joints is corrected.
- When the first solution does not explain the pictures, the other webcam leads once too.
- A new [check](../methods/checks.md#two-joints-that-do-not-explain-the-poses-in-which-both-moved) refuses two joints that
  do not explain the poses in which both moved.

These corrections were made with recordings of the earlier tests, so only new runs can show whether they hold.

## Test rules (written on 2026-12-31, before any run)

- The program does not change during the test (tag `hand-test-4-freeze`). The test runs once, and every run is reported.
- The machine is the simulated LEAP hand with 16 motors. The program gets no description of it.
- A program drew the ten camera positions at random, once, from the recommended range: 10 to 35 degrees around the hand,
  20 to 35 degrees up, 1.7 to 2.2 hand lengths away, with a view of 50 to 65 degrees. They are in
  `hand-test-4-runs.txt`. None of them was used in an earlier hand test. Each run has its
  own webcam faults.
- Each run has two webcams of 1280 x 720 pixels, 60 degrees apart.
- Fingertip errors are measured at 20 hand positions that the program has not seen, as in the earlier runs.
- One length on the hand is given, as a person would measure it. Everything else comes from the pictures. The hand is
  then moved along the line of sight to its real distance, because a webcam hardly shows this distance.
- The limits are those of the first three tests.

## Requirements to pass

| Requirement | Limit |
|---|---|
| Joints reported as learned that are wrong by more than 5 degrees, all ten runs | 0 |
| Joints learned, in every run | at least 12 of 16 |
| Largest error of each fingertip, in every run | 5 mm |

A run that has not ended after four hours counts as a run without a learned joint.

## Reproduce

    SECOND=60 NEURAL=models/locotrack SHOW=1 TIPS=1 \
      cargo run --release -p learner --example machine_trial -- leap <direction> <height> <distance> <view> <seed>

Each line of the runs file holds these words in this order.
