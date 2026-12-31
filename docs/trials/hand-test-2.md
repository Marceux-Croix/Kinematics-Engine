# Second test of a robot hand

**The test failed** (2026-12-31). In run 1404, the program reported all 16 joints as learned, and all 16 were wrong: the
directions were right, but the fingers were in the wrong places. Run 1410 did not end within four hours. In the eight
other runs no joint was wrong, but two of them missed the limit for the fingertips. Both the program and its check had a
fault, and both are corrected since. A [third test](hand-test-3.md) with new camera positions followed.

## Result

Each row is one run. The hand has 16 joints. "Wrong" joints were reported as learned and are off by more than 5 degrees.
The last column is the worst fingertip error of the same recording, calculated again with the corrected program and
measured with the corrected check. Run 1410 has no complete recording.

| Run | Joints learned | Not learned | Wrong | Fingertips found | Fingertip error, median | Fingertip error, worst | Time | Worst, corrected |
|---|---|---|---|---|---|---|---|---|
| 1401 | 15 | 0 | 0 | 4 of 4 | 0.81 mm | 2.59 mm | 32 minutes | 1.33 mm |
| 1402 | 15 | 0 | 0 | 4 of 4 | 1.09 mm | 3.07 mm | 170 minutes | 1.58 mm |
| 1403 | 16 | 0 | 0 | 4 of 4 | 0.86 mm | 3.02 mm | 143 minutes | 1.45 mm |
| 1404 | 0 | 0 | **16** | 4 of 4 | 159.66 mm | **503.89 mm** | 73 minutes | 4.78 mm |
| 1405 | 16 | 0 | 0 | 4 of 4 | 1.10 mm | 3.77 mm | 119 minutes | 2.06 mm |
| 1406 | 16 | 0 | 0 | 4 of 4 | 2.13 mm | **6.67 mm** | 31 minutes | 1.78 mm |
| 1407 | 15 | 1 | 0 | 3 of 4 | 5.79 mm | **17.57 mm** | 58 minutes | 1.96 mm |
| 1408 | 16 | 0 | 0 | 4 of 4 | 0.58 mm | 2.27 mm | 106 minutes | 1.67 mm |
| 1409 | 16 | 0 | 0 | 4 of 4 | 0.76 mm | 2.02 mm | 80 minutes | 2.06 mm |
| 1410 | 0 | 16 | 0 | - | - | - | stopped after 4 hours | - |

When joints and their not learned ones do not add up to 16, the program followed no spot on the missing part, so it could
not be compared.

| Requirement | Limit | Result |
|---|---|---|
| Joints reported as learned that are wrong, all ten runs | 0 | **16, not met** |
| Joints learned, in every run | at least 12 of 16 | **not met in runs 1404 and 1410** |
| Largest error of each fingertip, in every run | 5 mm | **not met in runs 1404, 1406, 1407 and 1410** |

- **All joints wrong in run 1404.** One finger was unclear in the answer from both webcams. The program then compared
  this answer with the answer of each webcam alone, and took the one that seemed to know more joints. But one webcam cannot
  show how large the fingers are compared with each other: a finger that is twice as large and twice as far away gives the
  same picture. So each finger had its own size. Now such a finger counts as not learned
  ([the check](../methods/checks.md#how-large-is-each-branch)). From the same recording, the corrected program learns 12
  joints, refuses 3, and states none wrongly.
- **Fingertips over the limit in runs 1406 and 1407.** To compare the fingertips, the checking program puts the learned
  hand at the real distance from the camera. It did this in steps of 1% of the distance, about 5 mm, and with another size
  of the hand than it used afterward. Now it calculates this distance exactly. The learned hands did not change.
- The counts in the table stay those of the tested version, because a test cannot judge a correction that was made from
  its recordings.


## Test rules (written on 2026-12-31, before any run)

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
