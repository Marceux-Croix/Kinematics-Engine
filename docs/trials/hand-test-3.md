# Third test of a robot hand

**The test failed** (2026-12-31). No joint that the program reported as learned was wrong. Seven of ten runs met every
limit. In one run the program learned nothing, one run did not end within four hours, and in one run a fingertip was off by
8.49 mm.

## Result

Each row is one run. The hand has 16 joints. "Wrong" joints were reported as learned and are off by more than 5 degrees.

| Run | Joints learned | Not learned | Wrong | Fingertips found | Fingertip error, median | Fingertip error, worst | Time |
|---|---|---|---|---|---|---|---|
| 1501 | 0 | 14 | 0 | - | - | - | 190 minutes |
| 1502 | 15 | 0 | 0 | 4 of 4 | 0.43 mm | 1.28 mm | 103 minutes |
| 1503 | 16 | 0 | 0 | 4 of 4 | 0.46 mm | 1.58 mm | 46 minutes |
| 1504 | 0 | 16 | 0 | - | - | - | stopped after 4 hours |
| 1505 | 16 | 0 | 0 | 4 of 4 | 0.94 mm | 2.97 mm | 24 minutes |
| 1506 | 16 | 0 | 0 | 4 of 4 | 0.52 mm | 1.59 mm | 52 minutes |
| 1507 | 12 | 4 | 0 | 3 of 4 | 3.08 mm | **8.49 mm** | 151 minutes |
| 1508 | 16 | 0 | 0 | 4 of 4 | 0.46 mm | 1.35 mm | 141 minutes |
| 1509 | 12 | 2 | 0 | 3 of 4 | 1.29 mm | 4.18 mm | 55 minutes |
| 1510 | 16 | 0 | 0 | 4 of 4 | 0.54 mm | 1.83 mm | 179 minutes |

When joints and their not learned ones do not add up to 16, the program followed no spot on the missing part, so it could
not be compared. The same holds for a fingertip that was not found. In run 1509, the three fingertips that were found are
inside the limit, and the fourth could not be compared. The rules do not ask for all four, so the run counts as passed.

| Requirement | Limit | Result |
|---|---|---|
| Joints reported as learned that are wrong, all ten runs | 0 | 0, met |
| Joints learned, in every run | at least 12 of 16 | **not met in runs 1501 and 1504** |
| Largest error of each fingertip, in every run | 5 mm | **not met in run 1507 and in the runs without an answer** |

- **Run 1501.** The program could not tell how far away the hand was, so it reported every joint as not learned. Its
  message for most joints was that the camera is too far away to tell near from far. It had calculated a lens with a much
  wider view than the webcam really has. The cause was found later: the lens was free to change too early
  ([method](../methods/calculation.md#several-cameras)). Calculated again from the same recording, the lens is right within 5%, and
  12 joints are learned, all rightly.
- **Run 1504.** The program had looked at 306 hand positions and still wanted more. One of its last calculations alone
  took 57 minutes.
- **Run 1507.** The program could not decide which of two joints of one finger carries the other, and said so. But the
  spots of this finger still took part in the calculation. They pulled the calculated lens of the webcam away from the
  true one, and this made the other fingers less exact.
- **The version after the test.** While the test ran, faults that the [second test](hand-test-2.md) and the
  [sixth final test](scene-trial-exam-6.md) had shown were corrected. This newer version calculated the recording of run
  1507 again: its worst fingertip error is 2.67 mm. That is no test result, because only new runs can show whether it
  holds. The [fourth test](hand-test-4.md) did this, and it passed.

## Why there was a third test

In the [second test](hand-test-2.md), one run learned all 16 joints and still missed the limit for the fingertips. The
fault was in the program that checks the result. To compare the fingertips, it first has to put the learned hand at the
real distance from the camera. It did this in steps of 1% of the distance, about 5 mm, and with another size of the hand
than it used afterward. Now it calculates this distance exactly.


## Test rules (written on 2026-12-31, before any run)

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
