# Motors that count their steps

Some motors do not measure where they are. The program looks at the pictures to find out when such a motor lost steps.

An **open-loop stepper** is a motor that turns in small steps and has no sensor. Its position is the number of steps that
were sent. When something blocks it, or the load is too large, it stays behind and the count goes on. It then stands
wrong by whole groups of 4 steps. For a motor with 200 steps for each turn, one group is 7.2 degrees, divided by the
ratio of its gearbox. All later positions of this motor are wrong by that angle.

```mermaid
flowchart LR
  A[Move and look] --> B[Back to the start]
  B --> C{Points in place}
  C -->|yes| D[Keep the looks]
  C -->|no| E[Turn back, correct the count]
  E --> A
```

## Learn how each motor moves the points

**Problem.** Before the machine is learned, nothing tells which motor moves which point.

At the start position, each counting motor turns by 5 degrees (0.09 radians) to each side and back, with a look at each
place. This gives the pixels that each point moves for one radian. It needs no model of the machine. Points that moved less
than about 2.5 pixels count as still.

## Check after each move

**In:** the places of the points in the first picture, and their places now that all counts are back at the start.
**Out:** how far each motor stands from the start position, and how far off that number can be.

1. After each move, the machine goes back to the start position and looks.
2. The program finds the motor angles that explain best how the points moved. It makes the sum of the distances small, and
   not the sum of their squares. So a few points that were followed wrongly do not decide.
3. A motor is away when its angle is more than 0.6 degrees (0.01 radians) and more than 4 times its usual error.
4. If a motor is away, the looks of this move are thrown away, because nothing tells at which look the steps were lost.
5. The motor turns until the points are back in their places, and its count is corrected. The move is then made again.
6. If the same motor stays behind again on the same move, something is probably in the way. From then on, this motor stops
   4 degrees (0.07 radians) before that place. After 3 tries, the program leaves the move out.

At the end, all positions are changed to the present counts, so that the model agrees with what the motors say now.

## When the pictures are not enough

- **A part moves too little in the pictures.** The check could then miss lost steps of more than about 3 degrees. This
  happens mostly with the last, small part of an arm, also when no steps were lost. The joint and all
  joints that it carries are then unknown: "this motor only counts its steps, and its part moves too little in the
  pictures to show lost ones; move the camera closer".
- **The points are not found again.** Learning ends: "motor ... lost steps, and the pictures do not show where it stands
  now".
- **A second look at one joint** is refused on such a machine. Nothing shows that it still stands where the first run began.

After learning, the camera looks at the tip after a move to a place. A small error is corrected
([driving](driving.md)). If the correction does not help and a motor only counts, the machine stops: "A motor probably lost
steps". Moves of single joints are not checked.

## Limits

- A motor that loses steps and gets the same number back before the next look at the start is not noticed.
- If the only webcam is moved during the same move in which steps are lost, the lost steps are not noticed.
- An error below 0.6 degrees can stay.
- The count begins at zero when the motor gets power. A saved model does not fit after that, and the program does not notice
  it yet.
- This was tested only in simulation. In 16 runs with made-up points and with a random error of 0.4 pixels (two arms of 5 and
  6 joints, one or two webcams, lost steps in 12 runs), 75 of 90 joints were right, 15 unknown and none wrong. Without the
  check, 53 were right, 19 unknown and 18 wrong.

Motors that measure their position are not checked, and for them nothing changes.

**Files:** `crates/learner/src/homing.rs`, `crates/learner/src/step_check.rs`, `crates/learner/src/free_way.rs`,
`crates/workbench/src/uncounted.rs`, `crates/sim/src/stepping.rs`

Next: [a moved camera](moved-camera.md).
