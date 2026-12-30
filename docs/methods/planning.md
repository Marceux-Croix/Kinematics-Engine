# Planning a move

You choose a target, and the program finds a way there that hits nothing it knows about. A **joint** is a place where two
parts move against each other, like an elbow. The **tip** is the end of the link (rigid part) that is the most joints
away from the base. The gripper does not count. A machine with several arms has one tip on each arm.

```mermaid
flowchart LR
  A[Target] --> B[Joint positions]
  B --> C[Collision check]
  C --> D[Path]
  D --> E[Timing]
  E --> F[Preview]
```

## Reach a target

This finds motor positions that put the tip on the target.

**Problem.** The program knows where the tip is for given joint positions. It needs the opposite: joint positions for a
given place of the tip.

**In:** the target, the learned machine, and the present joint positions. **Out:** joint positions, or a message. When
you click in the picture, the target is at the same depth from the camera as the tip is now.

The program goes there in small steps (a method called damped least squares). This formula gives the turn of each motor
for one step toward the target:

$$
\Delta = J^\top\left(J J^\top + \lambda\,t\,I\right)^{-1} e,\qquad t = \text{sum of the diagonal of } JJ^\top
$$

- $e$: the way from the tip to the target.
- $J$: a table that says how the tip moves when each motor turns a little.
- $\Delta$: the step for each motor.
- $\lambda$: the damping. It keeps the step small when the arm is almost straight. There, a small move of the tip would
  need very large turns.
- $I$: the identity matrix.

In words: each motor turns more if its turning brings the tip closer to the target.

Each row is one setting of this search and why it has that value.

| Constant | Value | Reason |
|---|---|---|
| Damping at the start | 0.05; × 0.7 after a good step, × 3 after a bad one | Large steps when they work, small ones when not |
| Largest step | 8.6 degrees (0.15 radians) for each motor | The table $J$ is right only near the present position |
| Most steps | 200 | Limits the time |
| Other starts | 12 | The steps can get stuck at a joint limit |
| Target reached | within 1% of the distance from the base to the tip | The search itself stops at 0.1% |

The program takes the first result that is inside the joint ranges and touches nothing.

**Several tips.** Each tip has its own target. If one tip arrives, the joints of its arm usually stay, and the others go
on. A search has at most 60 steps of at most 14.3 degrees (0.25 radians) for each motor, and there are up to 60 other starts.

Each row is one way this can fail and the message you see.

| When it fails | Message |
|---|---|
| Too far away | "the tip cannot reach that place" |
| Every result touches something | "the machine would touch something there" |
| One of several tips does not arrive | "tip N cannot reach that place" |

**Files:** `crates/motion/src/reach.rs`, `crates/motion/src/reach_many.rs`, `crates/motion/src/tip.rs`,
`crates/motion/src/tip_goal.rs`

## Check for collisions

This says whether a position would make the machine hit something.

**Problem.** The machine must not hit itself, a box that you marked, or the floor.

**In:** joint positions. **Out:** free, or not free.

The program describes every link as a few **capsules**, which are bars with round ends. The formula gives the free space between two capsules:

$$
\text{gap} = d - r_1 - r_2
$$

Here $d$ is the shortest distance between the middle lines of the bars, and $r_1$, $r_2$ are their radii. A gap below
zero means contact. In words: the free space is the distance between the middle lines of the bars, minus both radii.

- **Shapes.** Capsules join the joints of each link. When at least 4 points were seen on a link, up to 12 more capsules
  reach from these to groups of seen points, and the first ones are made thinner. A point that is more than 1.3 times as
  far out as 9 of 10 points is left out as an error.
- **Solid shapes.** When the model holds [the solid shape](body-shapes.md#the-shapes-in-the-contact-check) of a part, the
  program checks its capsules too, with a capsule to each group of followed points outside them. Two such capsules may
  overlap by at most 8% of the machine's size, because solid shapes are a little too large. After a complete learning run
  in simulation, the shapes were so much too large that the planner found a way for only 9 of 1080 pairs of free positions.
  With the bars only, it found one for 316 pairs. The [measurement](body-shapes.md#after-a-complete-learning-run) has the details.
- **Blocked places.** The boxes that you marked, for every link except the base. Everything below the
  [floor](joint-ends.md#the-floor), for every link except the base and the link on the first joint.
- **Clearance.** The gap to a box or to the floor must be at least 1% of the machine's size, which is the sum of the
  distances between its joints. Between two parts of the machine it is 3%. The program also looks at the start pose and
  at each joint turned alone over its range. If two parts come closer there, half of that smallest gap is enough. If
  they overlap there, they may overlap that much again.
- **Not checked.** Two links that share a joint or a pin, because they always touch.

**When it fails.** The program does not know about an object that you did not mark. The
[safety process](safety-process.md) then stops the motor when it pushes too hard.

**Closed rings.** When several motors move one closed ring of parts, some positions would pull the ring apart. The
program calculates the gap at each pin. A position is not allowed when the gap is more than 1% of the machine's reach
larger than at the start position.

**Files:** `crates/motion/src/collision.rs`, `crates/motion/src/shapes.rs`, `crates/motion/src/cover.rs`,
`crates/motion/src/ring_gap.rs`

## Find a path

If the straight way is blocked, the program looks for a way around.

**Problem.** The straight way to the target can be blocked.

**In:** the present and the wanted joint positions. **Out:** a list of joint positions without contact between them.

1. The program tries the straight way first, and checks it about every 1 degree (0.02 radians).
2. If it is blocked, the program grows two trees of free positions, one from the start and one from the target. It adds
   random branches of at most 14.3 degrees (0.25 radians) until the trees meet. This method is called RRT-Connect.
3. It makes the path shorter: 150 times it takes two places on the path and connects them directly if this way is free.

The random numbers start the same every time, so the same question gives the same path.

Each row is one way this can fail and the message you see.

| When it fails | Message |
|---|---|
| The machine is already too close to something | "the machine touches something where it is now" |
| The target is blocked | "the machine would touch something at the target" |
| The trees do not meet after 4000 branches | "there is no free way to the target" |

**File:** `crates/motion/src/path.rs`

## Timing

The machine starts and stops gently.

**Problem.** A sudden start shakes the machine.

**In:** a path. **Out:** the joint positions for every moment.

On each straight piece of the path, the machine starts slowly and stops slowly. The first formula says how much of the
way is done at each moment, and the second how long the piece takes:

$$
s(\tau) = 35\tau^4 - 84\tau^5 + 70\tau^6 - 20\tau^7
$$

$$
T = \max\left(\frac{35\,l}{16\,v},\ \sqrt{\frac{7.514\,l}{a}},\ \sqrt[3]{\frac{52.5\,l}{j}}\right)
$$

- $\tau$: the share of the time that has passed, from 0 to 1. $s$: the share of the way that is done.
- $T$: the time for this piece, in seconds.
- $l$: the turn of the motor that moves the most, in radians.
- $v$ = 46 degrees (0.8 radians) per second: the highest speed.
- $a$ = 115 degrees (2.0 radians) per second squared: the highest acceleration (change of speed).
- $j$ = 688 degrees (12 radians) per second cubed: the highest jerk (change of acceleration).

The formulas use the values in radians.

In words: the piece takes as long as the slowest of the three limits asks for. Short pieces are limited by the jerk, and
long pieces by the speed. A turn of 57 degrees (1 radian) takes 2.7 seconds. Speed, acceleration and jerk are zero at
both ends, so the machine stands still for a moment at each corner of the path.

**File:** `crates/motion/src/timing.rs`

## Preview

You see a move on screen before the machine makes it.

For a single move that you ask for, the screen first shows it with a transparent machine, 3 times faster than the real
move. The real machine waits for it, at most 1.5 seconds. A routine that you run starts without this preview. If the motors moved by more than 1.7 degrees (0.03 radians) since the plan was made, the plan is no
longer right: "The machine moved meanwhile. Ask again."

**File:** `crates/workbench/src/planning.rs`

Next: [driving](driving.md).
