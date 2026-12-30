# Routines and teaching by hand

A **routine** is a saved list of steps that the machine can repeat for you. You build it on screen, or move the machine by
hand while the program records.

## Steps of a routine

Each row is one kind of step and what it stores.

| Step | What it holds |
|---|---|
| Position | A position for each motor |
| Tip | A place for the tip, the end of the last part of an arm |
| Several tips | A place for each tip, for a machine with several arms |
| Path | A recorded move by hand |
| Gripper | Open or close |
| Wait | A time |
| Repeat | The last steps once more, as often as you say |

A routine can have up to 5000 steps after the repeats are written out.

**File:** `crates/sequence/src/file.rs`

## Check and play

The whole routine is checked before the first move.

**Problem.** A routine that stops halfway can leave the machine in a bad place.

**In:** a routine and the learned machine. **Out:** a full plan, or the first step that is not possible.

1. The program [plans](planning.md) the whole routine before the first move. Each step starts where the one before it
   ends.
2. If one step fails, nothing moves. You see: "Step N (name) is not possible:" and the reason.
3. Then the plan runs as [any other move](driving.md#follow-a-plan).

**After a new learning run.** A place of the tip is only right for the machine model that it was saved with. Each
routine therefore holds a short number that is calculated from the joints of the model. If the number differs, steps
with a tip are refused: "the machine was learned again since; save this step again". Steps with motor positions still
work, because the motors did not change.

**Files:** `crates/sequence/src/plan.rs`, `crates/sequence/src/file.rs`, `crates/control/src/player.rs`

## Close the gripper

A gripper step closes until it holds something.

**Problem.** The program does not know how large the object is.

**In:** open or close. **Out:** done, with or without an object. This step needs a joint that you marked as the gripper.

The goal of the gripper motor is always only 2.3 degrees (0.04 radians) ahead. The step ends when one of these is true:

- The gripper is less than 0.11 degrees (0.002 radians) from the goal of the step.
- It did not get farther for 0.3 seconds. It then holds an object and keeps its goal, so that it goes on pressing
  gently.

**File:** `crates/control/src/grip.rs`

## Teach by hand

You move the arm yourself, and the program turns the recording into a smooth move.

```mermaid
flowchart LR
  A[Move by hand] --> B[Record]
  B --> C[Cut the rests]
  C --> D[Fewer places]
  D --> E[Smooth curve]
  E --> F[Collision check]
```

**Problem.** A hand trembles, and it moves unevenly. The recording has 50 positions for each second.

**In:** the motor positions while you guide the machine. **Out:** a smooth path that takes at least as long as your
move.

1. The program cuts the rests at the start and at the end, where no motor moved more than 0.11 degrees (0.002 radians) from one
   recorded position to the next.
2. It keeps only the positions that it needs. A position goes away if the straight line between its neighbors passes
   within 0.2 degrees (0.004 radians) of it. This method is called Ramer-Douglas-Peucker.
3. It places new positions along this path, 0.86 degrees (0.015 radians) apart, and rounds the corners in 8 passes.
4. It puts a smooth curve (a cubic B-spline) near these positions. The curve has no corners, so the
   machine does not have to stop in between.
5. It makes the move slower where the curve asks for more speed, acceleration or jerk than the
   [limits](planning.md#timing).
6. It checks 400 positions on the curve for contact. When the step is played, the machine first moves to the start of
   the curve along a [planned path](planning.md#find-a-path).

**When it fails.**

Each row is one way this can fail.

| Case | What the program does |
|---|---|
| The curve would touch something | It refuses: "the machine would touch something on the way" |
| The safety process stops the machine while you record | It drops the recording |

The [safety process](safety-process.md#follow-a-hand) explains how the machine follows your hand.

**Files:** `crates/sequence/src/demonstration.rs`, `crates/motion/src/curve.rs`

Next: [the safety process](safety-process.md).
