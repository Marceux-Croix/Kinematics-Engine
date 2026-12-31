# Learning a robot hand from two webcams (2026-12-29)

**Newer results.** Four tests with ten runs each followed on 2026-12-31. The [fourth one](../trials/hand-test-4.md) passed: all
10 runs met every limit, and no joint was wrong. This page describes the first four runs, with an older program.

The program tried to learn a simulated robot hand with 16 motors. It was not reliable then: four runs learned 14,
12, 11 and 0 joints, and no answer was wrong.

The hand has the shape of the real LEAP hand: four fingers, with one motor for each joint. A **joint** is a place
where two parts of a finger bend against each other. The program had no description of the hand.

The goal is that the program knows where each fingertip is within 5 mm. The first run found three of four fingertips
within 2.71 mm. Two other runs also found three, but with errors of up to 17.21 mm and 27.43 mm. This stage of
[the roadmap](../../ROADMAP.md) (M6) was therefore only partly done (PARTIAL) at that time.

![The simulated robot hand](new-machines/leap.jpg)

A picture from the simulated webcam: the hand on its stand.

## The four runs

Each row is one run. "Wrong" counts joints that the program reported as learned but that are wrong. The median error
is the typical one: half of the errors are smaller.

| Run | Joints learned | Joints not learned | Joints wrong | Fingertips found | Fingertip error, median | Fingertip error, worst | Time |
|---|---|---|---|---|---|---|---|
| 1 | 14 | 1 | 0 | 3 of 4 | 0.88 mm | 2.71 mm | 69 minutes |
| 2 | 11 | 4 | 0 | 3 of 4 | 6.46 mm | 17.21 mm | 94 minutes |
| 3 | 0 | 15 | 0 | none | - | - | 88 minutes |
| 4 | 12 | 4 | 0 | 3 of 4 | 10.68 mm | 27.43 mm | 148 minutes, on a server shared with other tests |

In run 3 the program put the hand 60% too near. It reported for every joint that the camera is too far away to tell
near from far.

The program looked at 402, 498, 466 and 498 hand positions in runs 1 to 4.

## Details of run 1

- 15 of the 16 joints could be compared with the true hand. 14 were correct and 1 was not learned.
- The directions of the learned parts were off by 0.6 degrees (median) and at most 1.0 degrees.
- Fingertip errors were measured at 20 hand positions that the program had not seen.
- The joint that was not learned is at the end of the second finger. The program says: "the surface is too plain to
  follow; add a sticker or a few pen marks".
- The joint that could not be compared has no followed spots of its own.

**How the fingertips were measured.** One length on the hand is given, as a person would measure it. The learned hand
is then laid on the true hand where the true hand really stands, because the program puts it 4% farther from the
camera than it is. Without that correction the median error is 9.65 mm. The 4% matters only when a target is given by
its position in the room, not relative to the hand or the picture.

## What is still open

- **A reliable result.** Runs 1 and 3 had the same camera position and the same webcam faults, but the program changed
  between them and chose other hand positions. Runs 2 and 4 had other webcam faults.
- In the full program with its window, one of two hands was still not understood after 43 minutes: all joints were
  marked as not learned. The cause is not known.
- **Time.** After a later change, the calculation uses all free processors, gives exactly the same result, and takes
  184 to 236 seconds instead of 463. The times in the table are from before that change.

## Conditions

The simulated hand (`sim:leap`) with two simulated cheap webcams (with noise, blur and unstable focus), two hand
lengths away, 60 degrees apart.

## Reproduce

    SECOND=60 NEURAL=models/locotrack SEEN=<folder> SHOW=1 TIPS=1 \
      cargo run --release -p learner --example machine_trial -- leap 20 25 2.0 55 <seed>

The words after `leap` are the direction, height, distance, view angle and webcam test run number. `SHOW=1` prints
the learned joints and `TIPS=1` prints the fingertip errors.
