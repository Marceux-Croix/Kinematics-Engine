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
than about 2.5 pixels count as still. A point that does not move evenly to both sides, or that goes more than twice as far as
most others, was followed wrongly and is left out.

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

## Check the start position after power-on

**Problem.** The count begins at zero when the motor gets power, wherever the machine stands. A saved model then puts all
parts in a wrong place, and the machine could hit something.

**In:** a saved model with the first picture of each camera, the places of the points in it, and how each motor moves them.
Also one new picture of each camera. **Out:** permission to drive, or the reason why not. Nothing moves for this look.

1. A camera counts only when the things behind the machine are where they were, within 2 pixels. So a moved camera confirms
   nothing.
2. The program finds the points of the first picture in the new one, and calculates how far each motor stands from the start
   position, as after each move of the learning.
3. The result decides. Each row is one case.

| The pictures show | What follows |
|---|---|
| All motors stand in the start position | The counts are set to the saved ones, and the machine can be driven |
| Motors stand beside it by at most 5.7 degrees (0.1 radians) | The counts are set from the pictures. Before you can drive, the machine must go to the start position and look again. It goes only when you press **Check the start position** |
| A motor stands farther away | Refused, with the motor and the angle |
| Too few points are found, although the camera stands where it stood | Refused. Something hides the machine, or it stands elsewhere |
| Every camera was moved | Refused. A person can confirm the start position |
| One motor moves its part too little to show 3 degrees | Refused. A person can confirm the start position |

The pictures come before the person: when a camera that was not moved does not show the machine in its start position, the
confirmation is refused. A model that was saved without the pictures still loads, and then only a person can confirm.

A machine that has just learned itself needs no check, because its motors had power all the time. When a motor stops
answering for one second, or when its count jumps by more than 17 degrees (0.3 radians) between two readings, all
motion ends and the start position must be checked again.

## Check while the machine is driven

After 10 moves, or when the counting motors together have turned by two whole turns, the program looks for lost steps. It
also does this once after each learning run.

```mermaid
flowchart LR
  A[Rest and tell the user] --> B[Go to the start]
  B --> C{Points in place}
  C -->|yes| D[Go back]
  C -->|no| E[Correct the count]
  E --> B
  C -->|still no| F[Stop]
```

1. The machine rests for 5 seconds. Then the window says that a check comes, and the machine waits for 5 seconds more. It
   never begins while a control is held, a sequence runs, or the machine is locked.
2. The machine goes to the start position on a [planned way](planning.md) that is checked for collisions. The last 3 degrees
   (0.05 radians) come from below, as in the learning, so that loose gears rest on the same side.
3. The program looks. When all points are in place, the machine goes back to where it was.
4. When a motor is away, the program looks a second time, because one bad picture must not change a count. When the second
   look agrees, the count is corrected by that angle, and the machine goes to the start position again. It then stays there,
   and the window names the motor.
5. After 4 corrections, or when a motor is more than 23 degrees (0.4 radians) away, the machine stops: "Probably motor ...
   lost steps, and the pictures do not show well enough where it stands now".
6. When the points are not found in 3 looks, the machine also stops, because something hides it or it stands elsewhere.

Stop ends the check at once, and the count of moves then begins again. Any other command that moves the machine ends it too.
From the second look that shows lost steps to the end of the correction, no other command can move the machine.

After a move of the tip to a place, the camera also looks at the tip. A small error is corrected
([driving](driving.md)). If the correction does not help and a motor only counts, the machine stops: "A motor probably lost
steps". Such a move still counts as one of the 10, because the look at the tip can correct one lost group of steps like any
small error and not notice that the count is wrong.

## Limits

- A motor that loses steps and gets the same number back before the next look at the start is not noticed.
- If the only webcam is moved during the same move in which steps are lost, the lost steps are not noticed.
- An error below 0.6 degrees can stay.
- Between two checks, up to 10 moves can be made with a wrong count. The way to the start position is then planned from a
  wrong place too.
- A motor whose part moves too little in the pictures is not checked while the machine is driven.
- When a joint near the base loses a whole group of steps, the outer parts can move too far in the pictures to be found
  again. The machine then stops and does not correct the count. In a test with a simulated SO-101 without gearboxes, one lost
  group (7.2 degrees) of the second or third motor was too much. An error of 1.3 degrees was measured rightly.
- When a camera was moved and found again, its old pictures of the start position no longer count. Without another camera
  there is no check until the machine learns again.
- A camera that sees nothing behind the machine, only a plain wall, cannot confirm the start position, because a moved camera
  would not be noticed.
- A person who confirms a wrong start position is believed when the pictures cannot tell. All positions are then wrong.
- The checks while driving were tested with one simulated arm of 4 joints and two simulated webcams, which showed 3 of the joints
  well enough.
- This was tested only in simulation. In 16 runs with made-up points and with a random error of 0.4 pixels (two arms of 5 and
  6 joints, one or two webcams, lost steps in 12 runs), 75 of 90 joints were right, 15 unknown and none wrong. Without the
  check, 53 were right, 19 unknown and 18 wrong.

Motors that measure their position are not checked, and for them nothing changes.

**Files:** `crates/learner/src/homing.rs`, `crates/learner/src/step_check.rs`, `crates/learner/src/free_way.rs`,
`crates/learner/src/start_look.rs`, `crates/safety/src/counts.rs`, `crates/workbench/src/zero/`,
`crates/workbench/src/arm/zero.rs`, `crates/workbench/src/arm/step_check.rs`, `crates/workbench/src/uncounted.rs`, `crates/sim/src/stepping.rs`

Next: [a moved camera](moved-camera.md).
