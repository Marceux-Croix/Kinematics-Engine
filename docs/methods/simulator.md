# The simulator

The simulator is a pretend machine and pretend webcams inside the computer, so that the program can be developed and
tested without hardware. It has never run on a real machine. The rest
of the program works through the same interface and gets the same kind of data. The real structure of the simulated
machine is known, so every result can be [measured](measuring-errors.md).

```mermaid
flowchart LR
  A[Motor goals] --> B[Simulated motors]
  B --> C[Positions of all parts]
  C --> D[Clean picture]
  D --> E[Webcam faults]
  E --> F[Program]
  F --> A
```

A **joint** is a place where two parts move against each other.

## Motors

The simulated motors lag and get warm like real ones.

**Problem.** Real motors do not go exactly where they are told. They lag, give way and get warm.

**In:** goals, speed limits and torque limits (torque is turning force). **Out:** position, speed, load and temperature.

The simulator calculates in steps of 2 milliseconds. This formula gives the speed that the simulated motor tries to reach:

$$
\omega = 12\,(q_\text{goal} - q),\qquad |\omega| \le \omega_\text{max}
$$

- $\omega$: the wanted speed in radians per second.
- $q$: the present position in radians, and $q_\text{goal}$ the goal.
- $\omega_\text{max}$: the speed limit.

In words: far from the goal the motor turns at full speed, and near the goal it slows down. Its speed changes by at most
20 radians per second in each second.

Each row is one real-world effect and how it is imitated.

| Effect | How it is simulated |
|---|---|
| Weight | Every part of an arm has a mass. The load of a joint follows from the masses that it carries. Weight does not move the motor off its goal |
| Contact | The table and the stops at the joint ends block the motion. The motor then pushes up to its torque limit |
| Friction | 6% of the full torque is added to the load while the motor turns |
| Loose gears | The part can stand a little off the motor position. It is off unless a test sets it |
| Heat | A loaded motor gets warmer, and cools down to 25 degrees Celsius |
| A hand | A person can pull a joint, with up to half of the full torque. If the pull is more than the motor can hold, the joint gives way |

**A hard table.** Tests can put an arm with one motor for each joint on a table that is tilted by about half a degree
and has waves of 0.3 mm. The table then pushes back like a stiff spring on the lowest corner of the arm's true shape.
Each motor feels this force by its lever, and gives way. The gears are springs too: at full torque a joint is 0.6
degrees from its motor on a hobby servo, and a tenth of that on an industrial arm. They have free play, the motor stops a
little short of its goal, and the position comes in steps. There is no friction along the table. All of this is off
unless a test asks for it.

**Steppers.** Tests can use motors that only count their steps. Such a motor loses steps when something blocks it, at a
chosen goal, or above a chosen load, always in whole groups of 4 steps. Its count does not show it. See
[motors that count their steps](lost-steps.md).

**Closed loops.** For a ring of four bars, the simulator calculates the exact place of the last pin as the crossing
point of two circles. This is another method than the one in the
[program](loops-and-gears.md#positions-of-the-followers), so a mistake in one does not hide in the other.

**Time.** The clock can run in real time, or as fast as the computer allows. Tests use the fast one.

**Files:** `crates/sim/src/motor.rs`, `crates/sim/src/arm.rs`, `crates/sim/src/world.rs`, `crates/sim/src/bus.rs`,
`crates/sim/src/stepping.rs`, `crates/sim/src/linkage.rs`, `crates/sim/src/clock.rs`, `crates/sim/src/hard_table.rs`,
`crates/sim/src/pressing.rs`, `crates/sim/src/outline_points.rs`, `crates/sim/src/rail.rs`

## Machines

These are the machines you can pretend to have. Each row is one name or group of names.

| Name | Machine |
|---|---|
| `so101`, `cr10`, `tm12` | Arms with the shape of real products |
| `so101+rail`, `cr10+rail` | The same two arms on a straight rail. The first motor slides the whole arm |
| `leap` | A hand with 16 motors |
| `desktop` | A simple arm made of bars |
| `bare`, `stickered` | The same arm with plain parts, or with stickers |
| `gripper`, `cr10+gripper`, `tm12+gripper` | An arm with a gripper |
| `random:<seed>:<joints>` | A random arm. The same number gives the same arm |
| `fourbar:<seed>`, `fourbar-open:<seed>` | A closed ring of four bars, and a similar machine without the ring |
| `unit-<seed>` | A small test machine with sliding jaws and a roller. The program does not learn it yet |
| `screw-<seed>` | The same, with parts that need several turns of their motor |

[Machines and cameras](../guide/machines-and-cameras.md) explains how to start them. The program is never told which
machine it is.

**File:** `crates/sim/src/by_name.rs`

## Pictures

The simulator draws what each webcam would see.

**In:** the positions of all parts, the place and the lens of a camera. **Out:** a color picture, 1920 × 1080 pixels in the program.
The tests also use other sizes.

- **Bars:** for each pixel, the simulator follows a line from the camera until it meets a part. It does this 4 times for
  each pixel, so that edges are smooth.
- **Real shapes:** the simulator draws the triangles of the 3D files, with shadow and gloss.
- **Lens:** the picture is bent a little, as in a real webcam ($k_1 = -0.08$, $k_2 = 0.02$; the
  [calculation](calculation.md#predict-the-pictures) explains these numbers).
- **Background:** around the real shapes there are different rooms, for example a plain wall, a desk, a shelf, a carpet, a curtain that moves, screens
  that change, a person who walks by, a workbench with tools on a pegboard, a window with blinds, and laboratory
  shelves.

**Files:** `crates/sim/src/render.rs`, `crates/sim/src/raster.rs`, `crates/sim/src/mesh.rs`, `crates/sim/src/scene.rs`,
`crates/sim/src/film.rs`

## Faults of a cheap webcam

**Problem.** A method that works with perfect pictures can fail with a real webcam.

A camera name that ends in `-poor` gives pictures with these faults, in this order:

Each row is one fault.

| Order | Fault | Value |
|---|---|---|
| 1 | The camera repeats its last picture | 5% of the pictures |
| 2 | The picture gets larger and smaller, because the automatic focus moves | up to 0.2% each way. At the edge of the picture this is 1.3 pixels |
| 3 | Blur that changes with the focus | radius 0.7 to 1.1 pixels |
| 4 | Noise in each color | standard deviation 6 of 255 steps |
| 5 | Compression in blocks of 8 × 8 pixels, as in JPEG | rounding step 14 for coarse detail, larger for fine detail |

**File:** `crates/sim/src/faults.rs`

## What the simulator leaves out

Some things that real hardware does are not imitated.

- Motion blur and the row-by-row readout of real cameras. The program looks only while the machine stands still.
- Cables, and parts that bend.
- Automatic exposure and white balance.

Results in simulation can therefore be better than with a real webcam.

Next: [how errors are measured](measuring-errors.md).
