# Second test of a robot hand (plan)

This test shows how often the present program learns a robot hand. The [first test](hand-test.md) found a fault: in one
run the joints of three fingers were in the wrong order and still counted as learned. The program was corrected with the
recording of that run. So only new runs can show whether the correction holds. The rules below were written on 2026-12-31,
before any run. The results come onto this page.

## Test rules

- The program does not change during the test (tag `exam-6-freeze`). The test runs once, and every run is reported.
- The machine is the simulated LEAP hand with 16 motors. The program gets no description of it.
- A program drew the ten camera positions at random, once, from the recommended range: 10 to 35 degrees around the hand,
  20 to 35 degrees up, 1.7 to 2.2 hand lengths away, with a view of 50 to 65 degrees. They are in
  `hand-test-2-runs.txt`. Each run has its own webcam faults.
- Each run has two webcams of 1280 x 720 pixels, 60 degrees apart.
- Fingertip errors are measured at 20 hand positions that the program has not seen, as in the earlier runs.
- The program that checks the result was corrected after the first test. It compared a part with the real part under its
  points only. Now it also compares it with the real part that the same motor moves. Without this, a right joint could
  count as wrong.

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
