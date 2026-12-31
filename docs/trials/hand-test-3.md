# Third test of a robot hand (plan)

This test shows how often the program learns a robot hand and how exactly it then knows the fingertips. The rules below
were written on 2026-12-31, before any run of this test. The results come onto this page.

In the [second test](hand-test-2.md), one run learned all 16 joints and still missed the limit for the fingertips. The
fault was in the program that checks the result, not in the program that learns. To compare the fingertips, the checking
program first has to put the learned hand at the real distance from the camera. It did this in steps of 1% of the
distance, about 5 mm, and with another size of the hand than it used afterward. Now it calculates this distance exactly.
The corrected check was made with recordings of the first two tests, so only new runs can show whether it holds.

## Test rules

- The program does not change during the test (tag `hand-test-3-freeze`). The test runs once, and every run is reported.
- The machine is the simulated LEAP hand with 16 motors. The program gets no description of it.
- A program drew the ten camera positions at random, once, from the recommended range: 10 to 35 degrees around the hand,
  20 to 35 degrees up, 1.7 to 2.2 hand lengths away, with a view of 50 to 65 degrees. They are in
  `hand-test-3-runs.txt`. Each run has its own webcam faults.
- Each run has two webcams of 1280 x 720 pixels, 60 degrees apart.
- Fingertip errors are measured at 20 hand positions that the program has not seen, as in the earlier runs.
- One length on the hand is given, as a person would measure it. Everything else comes from the pictures. The hand is
  then moved along the line of sight to its real distance, because a webcam hardly shows this distance.
- The limits are those of the first two tests.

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
