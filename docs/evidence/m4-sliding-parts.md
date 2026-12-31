# Learning parts that slide (2026-12-29)

This does not work yet: in six runs the program learned no moving part of a small simulated machine with sliding parts.

![The simulated machine: two orange jaws on rails and a blue roller](new-machines/unit-7.jpg)

One motor slides the two orange jaws toward each other. A second motor turns the blue roller. The third motor turns something
inside a housing, where the webcam cannot see it. The machine also has a pump, a heater and two sensors. The program was told
none of this. The machine exists only for this test.

**Result: the program finds the motors, the outputs (pump, heater) and the inputs (sensors), and says which motor
moves nothing that it can see. It does not learn the jaws and the roller from webcam pictures. No
answer was wrong.**

A slide that moves a whole arm along a rail was learned in [a later test](m4-arm-on-a-rail.md).

Each row is one run. The three machines differ only in the marks on their surface.

| Machine | Number of webcams | Moving parts found | Moving parts learned | What the program says |
|---|---|---|---|---|
| unit-1 | 1 | jaws as one part, roller | 0 | one part moves in a way that the program does not understand yet |
| unit-2 | 1 | jaws as one part, roller | 0 | the same |
| unit-3 | 1 | jaws as one part, roller | 0 | the same |
| unit-1 | 2 | both jaws, both as slides, roller | 0 | the motion is too small to tell whether this part turns or slides |
| unit-2 | 2 | jaws as one part, roller | 0 | the pictures do not show the lens well enough |
| unit-3 | 2 | jaws as one part, roller | 0 | the surface is too plain to follow |

In all six runs it says of the third motor: "the camera sees nothing move with this motor".

## Why the parts were not learned

- **Few spots to follow.** The jaws move 10 mm for each radian (57 degrees) that the motor turns. In the first
  look they change only about 100 of 921,600 pixels, so the program finds 36 to 46 spots on the whole machine in
  one picture. On an arm it finds 200 to 400.
- **Sliding parts do not show the lens.** The program also learns the camera lens from the motion, and only turning
  parts show it. Only the roller turns, and it has 10 to 16 spots.
- **Points drift on the small roller.** When it turns 23 degrees, points on its label drift 0.3 to 0.9 pixels, and points
  at its edge 1 to 4 pixels. This is enough to make the axis of the roller wrong by several degrees.
- **Two jaws look like one slow turn.** Spots on one jaw go right and those on the other go left, each at a constant
  speed. One part that turns less than 2 degrees about a line between them explains the pictures of one webcam
  equally well, to 0.14 pixels.

The last point caused a fault: for unit-3 the program first reported that slow turn as a learned joint. Now a few
spots that go the other way are enough to make it doubt the answer (`crates/estimator/src/coupled.rs`).

A wider first swing for motors that change little in the picture gave more spots but no more learned parts, so it
was not kept.

## What works on exact data

Sliding joints, two jaws on one motor, gears, several motors on one joint, and motors that move nothing are all
found when the program gets exact spot positions with added noise, without being told the machine type
(`crates/estimator/tests/`: `sliding.rs`, `actuation.rs`, `several_motors.rs`, `any_machine.rs`). The program can
drive such machines (`crates/workbench/src/arm/`).

## Conditions

One simulated cheap webcam (noise, blur and unstable focus) stood at direction 20 degrees around the machine, 25
degrees up, two machine lengths away, with a view angle of 55 degrees. The second one stood 60 degrees farther
around.

## Reproduce

The machine is `sim:unit-<seed>`, built in `crates/sim/src/sliding_machine.rs`. The trial program is
`machine_trial`:

    SEEN=<folder> NEURAL=<folder of the tracker> \
      cargo run --release -p learner --example machine_trial -- unit-1 20 25 2.0 55 <seed>

Add `SECOND=60` for the second webcam. The words are the machine, direction, height, distance, view angle and
webcam test run number.
