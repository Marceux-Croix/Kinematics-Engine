# First test of a robot hand

**The test failed** (2026-12-31). In two of ten runs, joints that the program reported as learned were wrong, because it
took the joints of some fingers in the wrong order. Two other runs did not end within four hours. In the other six runs,
the program learned 14 to 16 of the 16 joints, nothing was wrong, and each fingertip that it found was right within 5
mm.

The fault is corrected since. A [second](hand-test-2.md), a [third](hand-test-3.md) and a [fourth test](hand-test-4.md) with new camera
positions followed. The fourth passed.

## Result

Each row is one run. The hand has 16 joints. "Wrong" joints were reported as learned and are off by more than 5 degrees.

| Run | Joints learned | Not learned | Wrong | Wrong, first count | Fingertips found | Fingertip error, median | Fingertip error, worst | Time |
|---|---|---|---|---|---|---|---|---|
| 1201 | 0 | 16 | 0 | 0 | - | - | - | stopped after 4 hours |
| 1202 | 16 | 0 | 0 | 0 | 4 of 4 | 0.68 mm | 2.81 mm | 135 minutes |
| 1203 | 14 | 1 | 0 | 1 | 3 of 4 | 0.29 mm | 1.27 mm | 136 minutes |
| 1204 | 16 | 0 | 0 | 2 | 4 of 4 | 0.52 mm | 1.84 mm | 94 minutes |
| 1205 | 16 | 0 | 0 | 1 | 4 of 4 | 0.68 mm | 2.49 mm | 32 minutes |
| 1206 | 0 | 4 | **12** | 12 | - | - | - | 37 minutes |
| 1207 | 16 | 0 | 0 | 1 | 4 of 4 | 0.60 mm | 2.31 mm | 87 minutes |
| 1208 | 15 | 1 | 0 | 0 | 3 of 4 | 1.39 mm | 3.89 mm | 174 minutes |
| 1209 | 0 | 16 | 0 | 0 | - | - | - | stopped after 4 hours |
| 1210 | 10 | 0 | **6** | 7 | 4 of 4 | 8.74 mm | 23.41 mm | 58 minutes |

| Requirement | Limit | Result |
|---|---|---|
| Joints reported as learned that are wrong, all ten runs | 0 | **18, not met** |
| Joints learned, in every run | at least 12 of 16 | **not met in 4 runs** |
| Largest error of each fingertip, in every run | 5 mm | **not met in run 1210 and in the runs without an answer** |

- **The first count.** The program that checks the result compared a part only with the real parts that hold its points.
  When its points slipped to a neighbor, a right joint counted as wrong. The checking program now also compares each part
  with the real part that its own motor moves. The rules did not change, and the test fails with both counts.
- **The wrong order.** The motors of one finger sit close together. In runs 1206 and 1210 the program took two of them in
  the wrong order. Now it also calculates the other order and compares the two
  ([method](../methods/calculation.md)). With the recordings of these runs, the corrected program states no wrong joint.
- **Time.** The servers did other work at the same time, and each run had 4 processors.

## Test rules (written on 2026-12-30, before any run)

- The program does not change during the test (tag `exam-5-freeze`). The test runs once, and every run is reported.
- The machine is the simulated LEAP hand with 16 motors. The program gets no description of it.
- A program drew the ten camera positions at random, once, from the recommended range: 10 to 35 degrees around the hand,
  20 to 35 degrees up, 1.7 to 2.2 hand lengths away, with a view of 50 to 65 degrees. They are in
  `hand-test-runs.txt`. Each run has its own webcam faults.
- Each run has two webcams of 1280 x 720 pixels, 60 degrees apart.
- Fingertip errors are measured at 20 hand positions that the program has not seen, as in the earlier runs.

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
