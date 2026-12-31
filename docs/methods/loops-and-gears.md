# Gears, second parts and closed loops

This explains how the program handles motors that move more than one part, such as gears or a ring of bars. A motor does
not always turn one part by the same angle. There are three other cases:

- **Gears:** the motor turns, and the joint turns faster, slower or the other way. A joint is a place where two parts
  move against each other.
- **A second part:** one motor moves two parts, for example the two jaws of a gripper.
- **A closed loop:** bars form a ring. One motor drives one bar, and the other bars must follow. A ring of four bars,
  with the base as one of them, is a **four-bar**. The driven bar is the **crank**, and the others are the
  **followers**.

A joint without a motor of its own is a **passive joint**.

```mermaid
flowchart LR
  A[Points off the joint] --> B[Split into parts]
  B --> C{How many parts}
  C -->|Two| D[Second part]
  C -->|Three or more| E[Loop or gears]
  D --> F[Compare]
  E --> F
```

In the text below, a "gain" is how much lower the error of the [calculation](calculation.md) gets, and $\sigma$ is the
usual error of a followed point (its standard deviation). In simulation, four-bar linkages worked in 22 of 40 runs, and
small sliding parts do not work.

## Gears

A gear makes a joint turn faster or slower than its motor. This step finds that ratio.

**Problem.** With few points, a free gear ratio makes the axis uncertain. A machine without gears then gets a wrong
axis.

**In:** the calculated machine with all ratios at 1. **Out:** for each joint, a ratio, or still 1.

The formula says how far the joint turns when its motor turns:

$$
\text{joint angle} = r \cdot \text{motor angle}
$$

The number $r$ is the gear ratio. With 0.5, the joint turns half as far as the motor. In words: the joint's turn is the
motor's turn times the ratio.

1. The program calculates once more and lets all ratios change.
2. A ratio within 6% of 1, or within 4 of its own standard deviations, counts as 1.
3. It calculates again with the gears that are left. They stay only if together they gain, for each gear, more than
   $12\sigma^2$ and more than 0.5% of the whole error. If not, all ratios stay at 1.
4. A wrong ratio also spoils the [start values](calculation.md#start-values). So when some ratio is not 1, the program
   runs the whole search again with free ratios and keeps the best result. Each gear counts against a result by the same
   amount.

**When it fails.** A ratio very close to 1 is not found. The joint then has a small error in its angle.

**Files:** `crates/estimator/src/gears.rs`, `crates/estimator/src/answer.rs`

## A second part on one motor

One motor can move two parts, such as the two jaws of a gripper.

**Problem.** One axis cannot explain two jaws that move in opposite directions.

**In:** a calculated joint and the points that its motor moves. **Out:** two joints with the same motor, or no change.

The program first looks for [three or more parts](#find-the-parts-of-a-chain-of-bars). Then it looks for a second part.

1. **Suspect.** At least 8 points, and more than 20% of the points of the joint, are 3 times the noise (1.2 pixels) or
   more away from their calculated places. A joint with a free gear ratio that turns less than 7 degrees (0.12 radians)
   is a **slow joint**. It is also a suspect, and it skips the next step.
2. **Quick test.** The program looks for one more motion that explains at least 8 of these points, and at least 35% of
   them, to within 2 times the noise. Without it, there is no second part. When no joint is learned yet, the test is
   different: more than 40% of the points on the machine must be far from their calculated places.
3. **Split.** The program divides the points into two groups by the way that they move in the picture.
4. **Calculate.** It calculates machines with two joints. The two parts can be side by side, or one can carry the other.
   Side by side is simpler, so another order must be 3% better.
5. **Accept.** The new machine must lower the error by at least 3%. Both joints must have at least 8 points and pass the
   [checks](checks.md), and they must not move alike. If a slow joint is split and no joint is learned yet, the checks
   are not needed. Two joints move alike when their axes differ by less than 15 degrees and 6% of the machine's size,
   and their speeds by less than 10%.

The program makes up to 4 such tries.

**When it fails.** The joint keeps one part, and the motor gets the note "some points that this motor moves do not
follow its joint".

**Files:** `crates/estimator/src/answer.rs`, `crates/estimator/src/coupled.rs`, `crates/estimator/src/second_part.rs`

## Find the parts of a chain of bars

This step sorts the points that one motor moves into separate bars.

**Problem.** When one motor moves three or more parts, the program does not know which points belong together.

**In:** the points that one motor moves. **Out:** a crank and 2 or 3 followers, each with its points and its motion.

1. **Crank.** The crank turns by the same angle as the motor. The program takes three points at random and calculates
   how a part with these points would turn with the motor. Then it counts the other points that fit. It does this 96
   times with points from the whole picture, and up to 160 times with points that are close together. The largest group
   is the crank.
2. **Other cranks.** Another part can look like the crank in a small turn. The program keeps up to 3 choices, and the
   mirror image in depth of each.
3. **Followers.** All bars of a four-bar move in parallel planes. The program takes three points again, and lets this
   part turn and shift freely in the plane. The groups with the most points are the followers.
4. **Join.** Two groups are one part when one motion explains at least 90% of their points.
5. **Count.** The program keeps the two largest followers. It keeps a third only if it has at least 15% of the points.

A part needs at least 6 points. The motor must have pictures alone at 6 positions or more, and the start position
counts. A point fits a part when its median distance is below 2.2 times the noise. If this gives fewer than 3 choices
of crank, the program tries again with 3.0 and 4.0 times the noise.

**When it fails.** If there is no crank, or only one follower, the program uses the method for a second part.

**Files:** `crates/estimator/src/linkage_parts.rs`, `crates/estimator/src/bodies.rs`,
`crates/estimator/src/part_motion.rs`, `crates/estimator/src/same_part.rs`

## Find the pins

This step finds where the bars are joined to each other.

**Problem.** The motions of the parts do not say which parts are connected.

**In:** the motion of each part. **Out:** places where two parts share a pin.

A **pin** is a place that stays on both parts in every position, like the rivet of a pair of scissors. The formula says
that a pin must be at the same place seen from either part:

$$
R_a(k)\,p + s_a(k) \;=\; R_b(k)\,p + m\, s_b(k)\qquad\text{for every position } k
$$

- $R_a(k)$, $s_a(k)$: how part $a$ has turned and shifted in position $k$. $R_b(k)$, $s_b(k)$: the same for part $b$.
- $p$: the place of the pin at the start.
- $m$: the size of part $b$ relative to part $a$. One camera sees each part only without its size.

In words: move the pin with one part, move it with the other part, and both must arrive at the same place. The base does
not move, so a pin on the base is a place that stays where it is. The equation has $p$ and $m$ only as simple factors,
so the program solves it directly. A pin is possible when the median remaining error, seen in the picture, is below 12
times the noise.

**Files:** `crates/estimator/src/pins.rs`, `crates/estimator/src/linkage.rs`

## Loop or gears

A ring and a set of gears can look alike, so the program calculates both and compares.

**Problem.** In a small turn, a closed loop and a set of gears move almost alike.

**In:** the parts and their possible pins. **Out:** one machine, and sometimes a second one that is still possible.

1. The program builds each machine that the pins allow: closed loops, and machines in which gears turn each follower.
2. It calculates each one, also from 0.5, 0.7, 1.4 and 2 times the distance from the camera, because distance is
   uncertain here.
3. The best machine must win clearly. Another machine that drives a part in another way, and is worse by less than
   $25\sigma^2$ or by less than 3% of the error, stays possible.
4. The motor must have turned at least 40 degrees (0.7 radians). In a smaller turn, a part that turns slower looks the
   same as a part that is tilted more.

**When it fails.** Each row is one case and the message you see.

| Case | Message on the joint |
|---|---|
| No clear winner | "a closed loop and gears explain this part equally well; let the motor move farther" |
| The turn was too small | "the motor turned too little to show how its parts are connected; let it move farther" |
| More than a third of the points do not fit, a tenth of them or more moves together in its own way, a part turns otherwise than calculated, or no camera shows a part well enough | "one part moves in a way that the program does not understand yet" |

With several cameras, each camera first finds the parts alone. A camera whose points do not fit the machine is left out
for this part.

**Files:** `crates/estimator/src/linkage_search.rs`, `crates/estimator/src/linkage_contest.rs`,
`crates/estimator/src/settle_linkage.rs`, `crates/estimator/src/linkage_check.rs`,
`crates/estimator/src/linkage_views.rs`

## Positions of the followers

No motor reports where a bar without a motor is, so the program calculates it.

**Problem.** No motor tells the position of a passive joint. It follows from the pin that closes the loop. For most
positions of the crank, two positions of the followers are possible.

**In:** the positions of the motors. **Out:** the positions of the passive joints.

1. The program starts at the start position, where the loop is closed.
2. It moves the crank toward its goal in steps of at most 5.7 degrees (0.1 radians).
3. After each step, it moves the followers until both halves of the pin meet again. Its first guess is that they go on
   as in the step before.

Because the steps are small, the followers never jump to the other possible position.

**When it fails.** If the loop cannot reach a position of the crank, the pin stays open. In the
[calculation](calculation.md#what-is-made-as-small-as-possible), an open pin counts as error.

**Files:** `crates/mechanism/src/passive.rs`, `crates/estimator/src/loops.rs`

Next: [slides](slides.md).
