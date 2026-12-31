# Driving

This is how the program moves the machine once it has learned it. It sends the motors new goals 50 times each second,
and after a move it looks at the tip with the camera and corrects the position. A **joint** is a place where two parts
move against each other. The **tip** is the end of the last part of an arm.

## The control cycle

The control cycle is a short loop that keeps the motors supplied with goals.

**Problem.** The motors need new goals at a steady rate, while slow work goes on at the same time.

**In:** your commands, the plan, and the measured motor positions. **Out:** a new goal for each motor, 50 times each
second.

```mermaid
flowchart LR
  A[Alive signal] --> B[Read joints]
  B --> C[Next goal]
  C --> D[Safety process]
  D --> E[Motors]
  E --> A
```

In each cycle of 20 milliseconds, the program does this:

1. It tells the [safety process](safety-process.md) that it is still running, and reads the state of the safety process.
2. It takes news from learning, from the cameras and from the planner. These run at the same time in other threads, so
   that slow work never delays the cycle.
3. It reads the motor positions.
4. It calculates the next goal and sends it to the safety process. Only that process talks to the motors.
5. It sends the state to the screen.

**Files:** `crates/workbench/src/arm.rs`, `crates/workbench/src/control.rs`

## Follow a plan

A planned move waits for any motor that falls behind.

**Problem.** A motor can fall behind, for example under load. The other motors must then not run ahead, because the
machine would leave the checked path.

**In:** a [path with timing](planning.md#timing). **Out:** goals.

- The clock of the plan stops while a motor is 14 degrees (0.25 radians) or more behind. It goes on when the motor has
  caught up.
- **Pause** slows the clock down over 0.4 seconds. The machine stays on the path.
- The move is done when the plan's time is over and each motor is within 0.3 degrees (0.006 radians) of its goal.

**File:** `crates/control/src/mover.rs`

## Motors that only count their steps

A machine with such motors has two more rules. With a saved model, it is not driven before the pictures or a person have
confirmed its start position. And after 10 moves or a long way, it goes to its start position by itself, looks for lost
steps, and comes back. See [motors that count their steps](lost-steps.md). For all other machines, nothing of this runs.

**Files:** `crates/workbench/src/arm/zero.rs`, `crates/workbench/src/arm/step_check.rs`

## Drag a joint

You move a slider, and the joint follows. The program looks about 7 degrees (0.12 radians) ahead with the
[collision check](planning.md#check-for-collisions). Each row is one case and what happens.

| Case | Result |
|---|---|
| A contact is ahead | The machine stops: "The machine stopped, because it would touch something." |
| The slider asks for a place past the end of the range | The joint stops at the end of the range |
| A dragged joint comes no nearer to its goal for 2 seconds, for example because its gears give way | The drag ends where the joint is |
| A joint that follows the dragged one would leave its range | The machine stops: "The machine cannot move farther that way." |
| The machine is already too close to something | It may only move away from it |

**Files:** `crates/control/src/mover.rs`, `crates/control/src/hold.rs`

## Hold a control

The machine moves only while you keep a control pressed.

**Problem.** The machine must stop at once when you release the control, or when the connection breaks.

**In:** a direction, sent again and again while you hold the control. **Out:** a slow move in this direction.

Each row is one setting of this move and why it has that value.

| Constant | Value | Reason |
|---|---|---|
| End of the move | 0.25 seconds after the last signal | A lost connection counts as "released" |
| Speed of a joint | 29 degrees (0.5 radians) per second | Slow enough to react |
| Speed of the tip | 25% of its distance from the base, per second | Fits small and large machines |
| Time to full speed | 0.25 seconds | A soft start and stop |
| Look ahead | 4 steps | The machine stops before a contact |
| Goal ahead of the machine | at most 5.7 degrees (0.1 radians) | The machine does not jump when it was blocked |

When you move the tip, it follows a straight line. In each cycle, the program calculates the small joint turns for the
next step on this line, as for [reaching a target](planning.md#reach-a-target). It also corrects the distance from the
line.

**When it fails.** Near a straight arm, some directions are not possible. If more than 10% of a step would go another
way, the machine stops and does not leave the line: "The machine cannot move farther that way."

**Files:** `crates/control/src/jog.rs`, `crates/control/src/hold.rs`

## Correct the tip with the camera

The camera shows where the tip really stopped, and the program nudges it closer.

**Problem.** The learned machine has small errors, and an arm bends under its own weight. The tip then stops a little
beside the target.

**In:** the machine at rest at a target, and new pictures. **Out:** small extra motor turns, or no change. The program
does this for targets of the tip only, not for targets of single joints.

```mermaid
flowchart LR
  A[Wait] --> B[Take pictures]
  B --> C[Find points of the tip]
  C --> D[Calculate the error]
  D --> E{Good enough}
  E -->|no| F[Correct]
  F --> A
```

1. The program waits 0.4 seconds, and averages 3 pictures from each camera.
2. It looks for the learned points on the last part, near the places where the model expects them. It uses up to 32
   points of each tip for each camera. A direct match reaches only 5 pixels. When it finds fewer than 12 points of a
   tip, the program tries 9 shifts of all points together, up to about 24 pixels to each side, and keeps the shift that
   finds the most. If there are still fewer than 12, the
   [neural network](following-points.md#find-the-points-with-a-neural-network) looks for the rest.
3. It calculates the small shift and turn of the last part that explain the found points best. It assumes that small
   errors are more likely: usually 0.8% of the machine's size and 1 degree (0.02 radians). Points that are far off the
   common answer do not count.
4. The target minus the place where the cameras see the tip is the error. The program does not correct all of it, because
   the measurement is uncertain. This formula says how much it corrects:

$$
c = e\,\left(1 - \left(\frac{\sigma}{|e|}\right)^2\right)
$$

- $e$: the measured error of the tip. $|e|$: its length.
- $\sigma$: the uncertainty of this measurement.
- $c$: the correction. If $\sigma$ is as large as the error or larger, there is no correction.

In words: a clear error is corrected almost fully, and an uncertain one only in part.

5. The program moves the joints by the correction, through the same planner and the same safety process, and looks
   again.

Each row is one rule that limits a correction.

| Rule | Limit |
|---|---|
| Points that must agree | at least 12, and at least half of the found ones |
| Uncertainty of the measurement | at most 1.2% of the machine's size |
| Good enough | an error below 0.2% of the machine's size |
| Each correction must help | by at least 10% of the error |
| Corrections | at most 3 |
| Turn of a motor by one correction | at most 9 degrees (0.15 radians); a larger correction is not made |

**How much it helps.** Each row is one simulated machine with a model that is as wrong as a well learned one: every axis is
off by 0.5 degrees and every joint by 1% of the machine's length. Two cheap webcams of 1920 x 1080 pixels look at 20 targets.
The numbers are the typical tip error.

| Machine | Without | With, neural network | With, simple tracker |
|---|---|---|---|
| SO-101 | 1.88 mm | 1.44 mm | 1.35 mm |
| CR10 with a gripper | 4.83 mm | 2.51 mm | 2.30 mm |
| LEAP hand | 1.88 mm | 1.64 mm | 1.67 mm |

The next table shows the larger errors, and at how many places of a tip the first look was usable. The LEAP hand has four
tips, so it has 80 places.

| Machine and tracker | Usable looks | 90% of the errors are below | Worst error |
|---|---|---|---|
| SO-101, without correction | | 4.05 mm | 4.09 mm |
| SO-101, neural network | 13 of 20 | 4.05 mm | 4.09 mm |
| SO-101, simple tracker | 11 of 20 | 4.05 mm | 4.09 mm |
| CR10, without correction | | 6.90 mm | 8.84 mm |
| CR10, neural network | 17 of 20 | 5.09 mm | 6.90 mm |
| CR10, simple tracker | 15 of 20 | 5.81 mm | 6.90 mm |
| LEAP hand, without correction | | 3.52 mm | 5.36 mm |
| LEAP hand, neural network | 37 of 80 | 3.30 mm | 5.36 mm |
| LEAP hand, simple tracker | 24 of 80 | 3.37 mm | 5.36 mm |

The shifts of all points help most on the small machines. With direct matches only, the simple tracker had 5 usable looks on
the SO-101 and 17 on the LEAP hand, and the typical error stayed at 1.88 mm on both. On the CR10 it had 14 usable looks and
a typical error of 2.13 mm, which is a little better than now, but its worst error was 7.20 mm.

The largest errors often stay. At a target where the last part has turned far from the way it stood in the first
picture of the learning, the program finds too few points and corrects nothing. Other pictures of the learning run, as steps
between the first picture and the present one, were tried and are not used. They gave more usable looks (15 of 20 on the
SO-101 and 17 of 20 on the CR10, with the simple tracker), but a typical error of 2.93 mm on the CR10, against 2.59 mm in the
same test without them.

**When it fails.** Without enough points, the machine stays where the model put it. If the corrections do not help: "The
camera could not make the tip more exact, so the machine stays here."

**Files:** `crates/workbench/src/correcting.rs`, `crates/workbench/src/tip_look.rs`,
`crates/workbench/src/looking.rs`, `crates/workbench/src/looking/patches.rs`,
`crates/workbench/src/arm/correction.rs`, `crates/motion/src/sighted.rs`

Next: [routines and teaching](routines.md).
