# Test results in pictures and numbers

The program moves a robot arm or another machine, watches it with webcams, and learns how it is built. In most
tests it learned simulated robot arms, but it did not learn everything: small sliding parts, many closed rings of bars
and some fingers of a robot hand stayed not learned. No real machine has been driven.

All machines are simulated, with the shapes of real ones. The one exception is a recording of a real arm, the
SO-101, used to test the part of the program that follows spots from picture to picture (the tracker).

Each row below is one group of tests.

| What was tested | What came out | Details |
|---|---|---|
| Learning two robot arms, the SO-101 and the CR10, from two cheap webcams (2026-12-29) | The program learned both arms with no description of them | [Screen pictures](#learning-two-arms-2026-12-29) |
| Using a learned arm: finding where each joint stops, moving to targets, repeating positions (2026-12-29) | The arm never touched anything and never moved past a stop. On one arm, positions measured through the camera missed the limit | [Using a learned arm](m3-true-shapes.md) |
| Add-on programs, the window, work with no network and no graphics card (2026-12-29) | All checks passed. Some used a small test add-on or made test data | [Add-ons and window](m3-m4-acceptance.md), [graphics card](p3-no-graphics-card.md) |
| Two different webcams, and one 4K webcam (2026-12-31) | Different webcams work together: the whole arm in 14 of 16 runs. A 4K webcam hardly helps | [Two different webcams](../trials/two-different-webcams.md), [4K webcam](../trials/large-picture-test.md) |
| Windows (2026-12-31) | The program builds on Windows itself, all tests pass, and learning works | [Windows](p4-windows.md) |
| A small simulated machine with sliding parts (2026-12-29) | Does not work: it found the motors, but learned no moving part from webcam pictures in six runs | [Sliding parts](m4-sliding-parts.md) |
| An arm on a sliding rail, one and two webcams (2026-12-30) | The program learned the rail in all eight runs. One run also states a wrong joint at the end of the arm | [Arm on a rail](m4-arm-on-a-rail.md) |
| Four bars joined in a closed ring with one motor (2026-12-29) | More than half stayed not learned | [Four-bar rings](m5-four-bar.md) |
| A robot hand with 16 motors (2026-12-31) | All 10 runs of the last test met every limit, and no joint was wrong. In 3 runs, one of the four fingertips was not found | [Last test](../trials/hand-test-4.md), [first runs](m6-hand.md) |
| Following spots on a real SO-101 (2026-12-28) | For turns up to 30 degrees, the simulation was not easier than the real recording | [Below](#the-point-tracker-on-a-real-so-101-2026-12-28) |

A **joint** is a place where two parts of a machine move against each other.

## Simulated arms with the shapes of the real robots (2026-12-28)

![The black SO-101 arm in six backgrounds](so101-six-scenes.jpg)

The SO-101 arm in front of six backgrounds: plain, wood, a full desk, a shelf of books, a black and white pattern,
and a person who walks behind it.

![The white CR10 arm in six backgrounds](cr10-six-scenes.jpg)

The CR10 arm in the same six kinds of background. The shapes of both arms come from their makers (see
`crates/sim/assets/`).

## The point tracker on a real SO-101 (2026-12-28)

The program followed spots on a real arm about as well as on a simulated copy of it, or better, while no joint had
turned more than 30 degrees. That is about the range that learning uses. With larger turns the simulation is
easier than the real recording, and most spots are lost in both.

The real pictures are from the public dataset `lerobot/svla_so101_pickplace` on Hugging Face (license Apache 2.0):
the camera named "up", the first ten recordings, 2285 pictures of 640x480 pixels. The simulated SO-101 made the same
motion in front of a simulated cheap webcam (with noise, blur and unstable focus) from three similar camera
positions.

![The real arm on the left and the simulated arm on the right, at the same moment](real-so101/real-and-simulated.jpg)

The real arm (left) and the simulated arm (right) at the same moment of the motion.

![The real arm at the start, covered with colored dots, and after a large turn, with few dots left](real-so101/followed-spots.jpg)

Each colored dot is a spot that the program follows on the real arm. At the start (left) there are many. After a large
turn (right) the program has lost most of them.

Each row below groups the pictures by how far the most-turned joint had moved from its start. A share of 1.0 means
that the program could follow all the moving spots.

| Largest turn of any joint (degrees) | Number of pictures | Share of spots followed, real arm | Share of spots followed, simulated arm (range over three camera positions) |
|---|---|---|---|
| 0 to 5 | 97 | 0.96 | 0.85 to 0.88 |
| 5 to 10 | 35 | 0.69 | 0.22 to 0.48 |
| 10 to 15 | 332 | 0.74 | 0.62 to 0.65 |
| 15 to 20 | 386 | 0.71 | 0.58 to 0.60 |
| 20 to 30 | 73 | 0.28 | 0.26 to 0.27 |
| 30 to 45 | 99 | 0.14 | 0.17 to 0.18 |
| 45 to 70 | 284 | 0.08 | 0.13 to 0.14 |
| 70 to 120 | 979 | 0.09 | 0.18 to 0.20 |

## Gripper and stickers (2026-12-28)

Printed stickers on the moving parts doubled the number of joints learned on the smooth white CR10. They did little
for the SO-101. Numbers are in [the camera and background tests](../trials/scene-trial-findings.md#stickers-and-a-gripper).

![The CR10 arm without and with stickers](gripper-and-stickers.jpg)

Left: the smooth white CR10 with a gripper (a two-finger hand). Right: the same arm with three stickers on each moving
part.

## Learning two arms (2026-12-29)

The program learned the SO-101 and the CR10 with a gripper from two simulated cheap webcams. It had no description
of the arm at the start. The cameras stood at directions 20 and 80 degrees around the arm, 25 degrees up, and 2 arm
lengths away.

![The program window with a blue line drawing over the SO-101](m1-true-shapes/so101-side-camera.jpg)

The blue dots are the joints that the program found on the SO-101, and the blue lines are the parts between them,
drawn over the camera picture. More screen pictures: [the SO-101 being driven](m1-true-shapes/so101-drive.jpg) and
[the CR10](m1-true-shapes/cr10-side-camera.jpg).

## Other pictures

[`new-machines/`](new-machines/) shows the simulated machines that are not arms.

## Reproduce

Film one of the backgrounds:

    cargo run -p sim --example film -- so101 shelf 35 25 2.2 50 30 | ffmpeg -f rawvideo \
      -pix_fmt rgb24 -s 1280x720 -r 15 -i - film.mp4

Film an arm with gripper and stickers:

    cargo run -p sim --example film -- cr10+gripper+stickers plain 200 25 1.6 50 1
