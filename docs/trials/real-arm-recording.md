# Test: learning a real arm from a recording

The program was given recorded pictures and motor positions of a real arm with six motors. It did not reliably learn
the arm: it reported 0 to 3 of the 6 joints as learned, depending on how the recording was processed (2026-12-29).

Still, what it worked out predicts fairly well where spots on the arm appear in pictures it had not used: typically
within 0.67 to 0.78 pixels. Assuming that nothing moves would be off by 3.5 to 4.6 pixels.

A **joint** is a place where two parts of an arm move against each other, and its **axis** is the line it turns about.
The program had no camera data and no description of the arm. There are no true values for this arm, so a good
prediction does not prove that the learned arm is correct.

## The four ways of processing

The part of the program that follows spots from picture to picture is the tracker. There is a simple one and one that
uses a neural network. "2x" means that the pictures were first enlarged to twice the size, which adds no information,
but the program then finds more spots. All pixel figures are in pixels of the original recording.

Each row is one way of processing. The "from 80%" column uses only part of the arm positions for the calculation.

| Processing | Spots followed | Joints learned, from all positions | Joints learned, from 80% | Pixel error |
|---|---|---|---|---|
| Simple tracker | 104 | 0 | 0 | 0.71 |
| Neural tracker | 104 | 1 | 3 | 0.59 |
| Simple tracker, 2x | 260 | 3 | 3 | 0.63 |
| Neural tracker, 2x | 271 | 0 | 0 | 0.50 |

The next table shows predictions for arm positions that were left out of the calculation. Errors are in pixels.

| Processing | Typical (median) error | 99 of 100 errors are below | Worst error |
|---|---|---|---|
| Simple tracker | 0.69 | 4.4 | 31 |
| Neural tracker | 0.78 | 5.2 | 19 |
| Simple tracker, 2x | 0.68 | 16 | 30 |
| Neural tracker, 2x | 0.67 | 3.2 | 23 |

## What the calculations agree on

This is over 8 calculations (all positions and 80%, for each way of processing). Motors are numbered 0 to 5.

- Motors 1, 2, 4 and 5 turn about nearly the same direction (within 7.2 degrees). Motors 0 and 3 turn about a second
  one (within 6.6 degrees). The two directions are 81 to 92 degrees apart. Nothing told the program this.
- The axis of one motor differs between calculations by at most 3 degrees (motors 1 and 2), 6 to 9 degrees (motors 0,
  3 and 4) and 10 degrees (motor 5).
- All joints come out as turning joints, with one turn of the motor giving one turn of the joint (in one case 1.09).
- **The order of the joints along the arm is not known.** Four different orders came out. Motors 4 and 5 were always
  last. All orders predict the left-out positions about equally well.

## What can be checked

- The camera's file gives a measured focal length (how much the lens zooms) of 606.3. The program's values were 559,
  576, 625 and 530 from all positions and 649, 579, 513 and 519 from 80%: from 15% too low to 7% too high.
- The program assumed that the center of the lens is the center of the picture. The measured one is 8 pixels to the
  side.
- The program found strong bending of straight lines (lens distortion, -0.4 to -1.9). The camera's file states none.
  The arm fills only the middle of the picture, so the pictures say little about the lens.
- The camera's position, and the positions and order of the joints, cannot be checked.
- Spots that the tracker lost are not counted in the errors. The left-out positions lie inside the range of the others.
- The motor positions were taken to be in degrees. Nothing checks this.

## Why the joints are not learned

In most runs the program says "the surface is too plain to follow". Behind that message, calculations from parts of
the data put an axis more than 2.5 degrees apart.

- Too few spots is one cause, but not the only one: the original pictures give 104 spots, 5 to 23 on each joint. With
  2x pictures the simple tracker went from 0 to 3 learned joints, but the neural tracker from 1 to 0.
- A spot repeats to about 0.1 pixels, yet the calculation misses by 0.5 to 0.7. Something regular causes the rest. It
  was not measured; candidates are tracker drift as a part turns, play in the gears and errors in the motor readings.
- Motors 0 and 3 turn about parallel lines and move only 16 to 30 degrees. This probably makes the order uncertain.
  This was not tested.
- There are enough arm positions (455), and each motor could be told apart from the others.

## With the lens kept close to a usual webcam (2026-12-29, later)

Holding the lens close to usual webcam values ([lens test](lens-hold.md)) made the joint order stable, but still no
joint was learned. This used the neural tracker on 2x pictures, at five strengths, 10 calculations in all.

- All 10 calculations give the order 0-1-2-3-4-5.
- Between all positions and 80%, the axes differ by at most 3.4 degrees (motor 5), and by 0.2 degrees or less for
  motors 1, 2 and 3.
- Predictions of left-out positions stay the same (typically 0.67 to 0.68 pixels), so the strong bending had
  explained nothing.
- The first joint from the base moves only 12 to 14 spots, and calculations from parts of the data put its axis 3.1 to
  5.5 degrees apart. A doubt about the first joint puts every joint in doubt.
- The focal length is 17 to 18% too short.

## The recording

`toy_arm`, camera 0, from the Neural Jacobian Fields recordings (license MIT).

- 455 pictures of 640 x 480 pixels from one fixed camera: 45 sets of 10 arm positions and one set of 5. The arm covers
  about 100 x 220 pixels.
- The motor positions have no stated unit. The values are -12 to +21.
- Between neighboring positions in a set, 0 to 6 motors move by more than 0.5. The largest move between two neighbors
  has a median of 5.0 and a maximum of 7.6. Between sets the arm jumps (median 15, maximum 31).
- Motor 0 has the smallest range (15.5). The others have 31 to 34.
- There is one picture for each position and none in between. A quarter of the spots move more than 20 pixels from
  where they are in the starting position.
- In 17 pairs of positions where all motors are within 0.5 of each other, a followed spot differs by a median of 0.05
  to 0.12 pixels (90 of 100: up to 0.4 to 0.6).

## Method

The starting position is the one closest to the middle of each motor's range. Spots are picked from that picture and
from the two most extreme positions of each motor, and all other positions are followed from the start. The
program's two usual steps (`find_structure` and `fit`) then work out the arm. For
the prediction test, every fifth set of 10 positions was left out (90 positions).

## Reproduce

The test program is `crates/learner/examples/recording_trial/`. The pictures must be PPM files, so that no picture
library is needed:

    for f in rgb/*.png; do ffmpeg -i "$f" -pix_fmt rgb24 "ppm/$(basename "$f" .png).ppm"; done
    CAMERA=camera-known-answer.json NEURAL=models/locotrack SEEN=seen.json \
      cargo run --release -p learner --example recording_trial -- ppm joint_pos.json degrees

For a 2x run, add `-vf scale=1280:960:flags=bicubic` to `ffmpeg` and set `SCALE=2`. On 6 processors of a shared
server, following the spots took 1 to 12 minutes and each calculation 1 to 8 minutes.
