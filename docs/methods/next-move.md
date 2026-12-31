# Choosing the next move

The program chooses which way to move the motors next, so that each move teaches it as much as possible. All moves are
small turns around the **start position**, where the machine stood in the first picture. A **joint** is a place where two
parts move against each other.

```mermaid
flowchart LR
  A[Swing each motor] --> B[One motor alone]
  B --> C[Pairs]
  C --> D[Chosen moves]
  D --> E[Wider turns]
  E --> F[Joints in doubt]
```

## The order of the moves

The moves get more targeted as the program learns. Each row is one kind of move, in order.

**In:** the list of motors and the machine as calculated so far. **Out:** pictures at many positions.

| Step | Moves | What it shows |
|---|---|---|
| 1. Swing | Each motor 10 degrees (0.18 radians) one way and the other | Which pixels belong to the machine |
| 2. Alone | Each motor alone, 26 degrees (0.45 radians) to each side | [Which motor moves which part](finding-the-structure.md), and the axis |
| 3. Pairs | A joint together with the joint that carries it, 4 combinations of −26 and +26 degrees (0.45 radians) | How two axes lie relative to each other. The view angle of the camera |
| 4. Chosen | Up to 6 positions with all motors | What is still least certain |
| 5. Wider | Up to 3 motors, each alone, to both sides, up to 2 rounds | Joints that are in doubt after a small turn |
| 6. In doubt | Up to 3 pairs in each round, up to 4 rounds | Joints that are still in doubt |

The motors go to each position in steps of at most 5 degrees (0.09 radians), and the program takes pictures at every
step. The points then never jump far between two pictures. After each position, the machine goes back to the start.
There the program also checks [motors that only count their steps](lost-steps.md).

On a machine with several arms or fingers, pairs on different arms move at the same time to save time.

Steps 3, 5 and 6 plan several positions at once. The machine goes to these without waiting until the points in the earlier
pictures are found. It waits only when the program needs them to plan the next moves. The result is the same as with
waiting. Motors that only count their steps are the exception: with them, the program waits every time.

A turn of 26 degrees (0.45 radians) is not enough for every joint. Steps 5 and 6 look again at the joints in doubt. When the
chosen positions stop before 6, one round of step 6 comes before step 5.

**Files:** `crates/learner/src/routine.rs`, `crates/learner/src/watcher.rs`, `crates/learner/src/explore.rs`,
`crates/learner/src/pairs.rs`

## The chosen positions

Here the program picks, from a few random positions, the one that will teach the most.

**Problem.** Many positions teach nothing new.

**In:** the calculated machine with its uncertainty. **Out:** the next position.

1. The program draws 16 random positions within ±26 degrees (0.45 radians) for each motor.
2. For each one, it calculates what the camera would see.
3. **If other machines are still possible:** it takes the position in which they differ most from the calculated machine
   in the picture. The difference must be more than 2 times the noise (0.8 pixels). One look there can rule machines
   out. The idea comes from Bongard, Zykov and Lipson (2006).
4. **Otherwise:** it takes the position that makes the expected error of the tip smallest. The tip is the point of the
   machine that lies farthest from an axis.
5. It stops when the best position lowers this error by less than 1%, or after 6 positions.

The program estimates how far off the tip could be with this formula, and picks the position that lowers it most:

$$
e = \frac{1}{L}\sqrt{\sum_j \left(\sigma_{d,j}^2\,R_j^2 + \sigma_{p,j}^2\right)}
$$

- $e$: the expected error, as a share of the size of the machine.
- $L$: the size of the machine, measured from the first joint to the farthest point.
- $R_j$: the distance from axis $j$ to the farthest point of the machine.
- $\sigma_{d,j}$: the standard deviation (usual error) of the direction of axis $j$, in radians.
- $\sigma_{p,j}$: the standard deviation of the place of axis $j$.
- The sum goes over all joints that are calculated.

In words: a tilted axis moves the tip by the tilt times the distance, a shifted axis moves it by the shift, and all
errors add up as squares. A joint that slides counts with its way instead of $R_j$, and only its direction counts.

To predict the effect of a new position, the program adds the expected sightings to the
[uncertainty table](calculation.md#how-large-is-the-error-of-the-result) and calculates it again. It assumes that the
same points are visible as in the most similar position so far.

**When it fails.** Without a calculated machine, the program takes a random position.

**Files:** `crates/estimator/src/next_pose.rs`, `crates/estimator/src/telling_pose.rs`

## Wider turns

A joint that is still unsure gets a bigger swing.

**Problem.** A small turn bends the path of a point only a little. The axis is then uncertain.

**In:** the joints that are in doubt, or whose [disagreement](checks.md#do-parts-of-the-data-agree) is above 2.1
degrees. **Out:** pictures with a larger turn of up to 3 motors.

Each row is one kind of motor and how far it turns.

| Case | Turn to each side |
|---|---|
| Usual | 69 degrees (1.2 radians) |
| The motor moves the points by less than 2% of the picture width | 138 degrees (2.4 radians) |

In the second round, the other motors stand elsewhere, so that the camera sees the part from another side. The program
draws 12 random positions of the other motors, within 34 degrees (0.6 radians). It calculates how exactly each one would
show the axis of the joint, and takes the best. That is often a position in which the part is closer to the webcam, or in
which its axis lies across the line of sight. On a machine with several arms, only motors that move the points little get a wider turn.

**When it fails.** Something can be in the way. The program goes step by step, and ends the turn where the motor no
longer follows.

**Files:** `crates/learner/src/explore.rs`, `crates/learner/src/wider.rs`, `crates/estimator/src/next_pose.rs`

## Joints in doubt

The last attempt turns an unsure joint together with its neighbor.

**Problem.** After the wider turns, some joints can still fail a check.

The program takes the least certain motors first. It turns each one together with a neighbor by ±18
degrees (0.32 radians). The neighbor is the carrier or a carried joint, whichever is less certain. For the other
motors, the program again compares 12 random positions, within ±26 degrees (0.45 radians), and takes the one that shows
the joint best. After each round it calculates again. It stops when no joint is in doubt, or
after 4 rounds.

**When it fails.** The joint stays "not learned", and the program gives the [reason](checks.md).

**Files:** `crates/learner/src/doubts.rs`, `crates/learner/src/places.rs`, `crates/learner/src/explore.rs`

## Look again at one joint

After learning, a person can pick one joint. The program then moves and films only what shows this joint, and adds that
to what it already knows. The new answer replaces the old one only when it knows at least as many joints.

**Problem.** A joint can stay unknown after all steps above. To learn the whole machine again takes long and throws the
good data away.

**In:** all data of the earlier run, and the motor of the joint. **Out:** the same data with the new pictures added.

1. **Go back.** The machine goes to the start position of the earlier run. The workbench first plans this way with the
   learned model and refuses when it finds no free way. A motor that carries weight stops a little
   short of its goal, so the program corrects the goals until the motors report the same positions as before.
2. **Open a new view.** The camera may stand elsewhere now. So it counts as a new camera with new points, as after a
   [bump](moved-camera.md#during-learning). The old pictures stay useful, because the machine is the same.
3. **Each motor alone.** The machine repeats step 2 of the table at the top, 26 degrees (0.45 radians) to each side. The new
   points must show which motor moves them. Without this step, joints that were known before became unknown in one of two
   trials. With half the turn both trials passed, but this saves only half a minute.
4. **Rounds for the joint.** Each round has these moves:

| Moves | Turn of the joint | Where the other motors stand |
|---|---|---|
| The joint alone, to both sides | As in [wider turns](#wider-turns) | The best of 13 positions: the start and 12 random ones within 34 degrees (0.6 radians) |
| The joint with its carrier, 4 combinations | 18 degrees (0.32 radians) | The best of 12 random positions within 26 degrees (0.45 radians) |
| The joint with one joint that it carries, 4 combinations | 18 degrees (0.32 radians) | The same |

The best position is the one that shows the axis of the joint most exactly, as in the wider turns. When the joint carries
several others, the least certain one turns with it. When neither a carrier nor a carried joint is known, the motors
beside it on the wire take their place. On a machine with several arms, a joint that moves its points well turns only 26
degrees (0.45 radians) to each side.

After each round, the program calculates the whole machine again from the old and the new pictures. It stops when the
joint is no longer in doubt, or after 3 rounds. The [checks](checks.md) and their limits are the same as in the usual
learning.

**How well it works.** On a simulated arm with six joints and one poor webcam, the first run made only small moves of 11
degrees (0.2 radians), and the camera then moved. A second look took under 4 minutes. At joint 3, the error of the axis
fell from 1.25 to 0.13 degrees. In another trial, joint 6 went from "not learned" to learned, and its error fell from
1.36 to 0.93 degrees. No other joint got worse in these two trials.

**When it fails.** The joint stays "not learned", with the reason. The run ends with an error when the machine has other
motors than before, or when it cannot come back to the start position. The way back to the start position is checked only
against the learned model, which is not exact for an unknown joint.

**Files:** `crates/learner/src/again.rs`, `crates/learner/src/one_joint.rs`, `crates/learner/src/places.rs`

## Limits of this method

- The program does not check these positions for contact before it goes there. The machine is not known yet. The
  [safety process](safety-process.md) stops a motor that is blocked. Keep the space around the machine free.
- An explorer plugin (an add-on) can select up to 14 positions instead of steps 3 to 6. If it fails, the built-in method
  takes over.

Next: [loops and gears](loops-and-gears.md).
