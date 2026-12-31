# Fourth test of a robot hand (plan)

This test shows how often the program learns a robot hand and how exactly it then knows the fingertips. The rules below
were written on 2026-12-31, before any run of this test. The results come onto this page.

In the [third test](hand-test-3.md), no joint was wrong, but 3 of 10 runs missed a limit. In one of them, the program
learned nothing, because it calculated a wrong lens. Three things are new since then
([method](../methods/calculation.md#several-cameras)):

- The lens stays at a usual value until the two webcams are joined and the order of the joints is corrected.
- When the first solution does not explain the pictures, the other webcam leads once too.
- A new [check](../methods/checks.md#two-joints-that-do-not-explain-the-poses-in-which-both-moved) refuses two joints that
  do not explain the poses in which both moved.

These corrections were made with recordings of the earlier tests, so only new runs can show whether they hold.

## Test rules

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
