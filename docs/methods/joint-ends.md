# The ends of the joints

This finds how far each joint can turn before it hits its stop, so that the program never forces it. A **joint** is a
place where two parts move against each other, like an elbow. No camera is needed: the motors feel the end.

**In:** the learned machine. **Out:** for each joint, the lowest and the highest position.

```mermaid
flowchart LR
  A[Move slowly] --> B{Held}
  B -->|no| A
  B -->|yes| C[Push firmly]
  C --> D[Back off]
  D --> E[Repeat, others moved]
  E --> F[Same place: end]
```

## Feel for the end

The program pushes each joint gently until something holds it.

**Problem.** A motor also stops at a cable, at the table, or at a stiff place.

The program does this for one joint after another, to both sides:

1. The motor turns slowly, at 29 degrees (0.5 radians) each second, with at most 35% of its full torque (turning force).
   Its goal is always only 2.3 degrees (0.04 radians) ahead, so that it never pushes hard.
2. The motor is **held** when it gains less than 0.11 degrees (0.002 radians) for more than 15 control cycles (0.3 seconds).
3. It then pushes with 60% of its torque. If it goes on, this was only a stiff place.
4. If it is still held, the program notes the position and moves back by 2.3 degrees (0.04 radians).
5. The program turns the neighboring motors by 17.2 degrees (0.3 radians), if that pose is free of contact, and repeats steps 1 to 4.
   This time it starts 14.3 degrees (0.25 radians) before the first position, if the way there is free.
6. If both positions are within 1.7 degrees (0.03 radians), this is the end of the joint. An obstacle such as the table
   would now be at another position.
7. The program sets the limit 2 degrees (0.035 radians) before the end.

Motors that turn one joint together move as one. The program does not measure a joint that two groups of motors move, or
that was not learned.

**Before each step,** the program checks with the learned machine whether it would touch itself or a box that you
marked. If so, it stops there and does not try. It does not know a table before you mark it.

**Files:** `crates/learner/src/probe.rs`, `crates/workbench/src/limits.rs`

## When no end is found

Sometimes there is no real end to find. Each row is one such case, what the program does and what it tells you.

| Case | What the program does | Message |
|---|---|---|
| The two positions differ, or the machine would touch something | It takes the nearer of the two positions, less 2 degrees | "something blocks it before its end stop" |
| The motor does not report its load | It uses the range that it visited during learning | "the motor does not report its load, so the limits are the farthest positions that it has reached" |
| A turning joint went 172 degrees (3.0 radians) without an end | It uses this range | "no end stop within half a turn, so half a turn is the limit" |
| A sliding joint went as far as the machine is large | It uses this range | "no end stop within one machine length, so that length is the limit" |
| The safety process stops the machine | It waits up to 2 minutes for you to release it, and tries again, 3 tries in all | The reason of the stop |

**Files:** `crates/workbench/src/limits.rs`, `crates/workbench/src/limits/travel.rs`

## The floor

The program remembers how low the machine has been and keeps planned moves above that.

During learning and during this search, the program remembers the lowest place that a moving part reached. The base and
the part on the first joint are not counted. From then on, planned moves keep the other parts above this height. A
table that the machine stands on is below every place that it reached, so these moves stay off the table, within the
error of the learned model. The [planner](planning.md) uses this floor.

**File:** `crates/workbench/src/limits.rs`

Next: [size and model file](size-and-model-file.md).
