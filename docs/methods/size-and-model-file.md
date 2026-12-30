# Size and the model file

This turns the learned shape into real millimeters and saves it to a file that other software can read. The camera shows
the shape of the machine but not its size, so you measure one length, and the program calculates all others. It also
finds which way is up.

- An **axis** is the line that a joint turns about.
- A **joint** is a place where two parts move against each other. A **link** is a rigid part between joints.

## One length gives the size

One ruler measurement sets the size of everything.

**Problem.** One camera cannot tell a small machine close by from a large machine far away. In the calculated machine,
all lengths have the right proportions, but no unit.

**In:** one length in millimeters. **Out:** the scale, in millimeters for each unit of the model.

The formula gives the number that turns model lengths into millimeters:

$$
s = \frac{l_\text{measured}}{l_\text{model}}
$$

- $l_\text{measured}$: the distance that you measured, in millimeters.
- $l_\text{model}$: the same distance in the model.
- $s$: the scale. The program multiplies every length with it. Angles stay the same.

In words: divide the length you measured by the same length in the model.

You measure the distance between the axes of two neighboring joints. The program offers only pairs that work well:

- Both joints are learned and turn.
- Their axes are more than 5% of the machine's size apart. On a shorter distance, a small reading error becomes a large
  error of the size.

Axes that differ by less than about 6 degrees count as parallel. For other axes, the distance is the shortest distance
between the two lines.

An error of 1% in your measurement makes every length wrong by 1%. The uncertainty of the model adds to this.

Each row is one way this can fail.

| When it fails | Message |
|---|---|
| Zero or a negative number | "the length must be more than zero" |
| The axes meet, or a joint is not learned | "these two joints cannot be used, because their axes meet or are not known" |

Without a length, you can still drive the machine and repeat moves. Distances then have no unit.

**File:** `crates/mechanism/src/scale.rs`

## How sure each position is

The model stores an uncertainty for each point on the machine and for each webcam position.

**Problem.** A point can be wrong for two reasons. The point was not followed exactly in the pictures, or the axes and
lenses, on which its position depends, are a little wrong.

**In:** the finished calculation, with the uncertainty of the axes, lenses and camera positions. **Out:** one length for
each point and each webcam position. The true position is usually within about this length.

1. The program changes one axis, lens or camera value by a very small amount.
2. Each point moves to its new best position, and the program measures this shift. All lengths keep the same unit: the
   mean distance of the points from the first webcam is 1.
3. It repeats this for each value.
4. It adds all shifts, weighted with the uncertainty of the values, and the point's own error:

$$
\sigma^2 = \operatorname{trace}\left( J \, C \, J^T \right) + \sigma_\text{own}^2
$$

- $J$: the shift of the position for each value.
- $C$: how uncertain the values are, and how their errors depend on each other.
- $\sigma_\text{own}$: the point's own error. It is 0 for a webcam.
- $\sigma$: the stored uncertainty.

If [the checks](checks.md) found that a joint's direction can be wrong by a larger angle, the program uses the larger error.

**Test.** Four simulated arms were each learned eight times with new random errors in the pictures. The positions of the
points varied by 0.82 of the stored uncertainty (median), and those of the webcams by 0.42 to 0.98 of it.

**When it fails.** When the pictures do not show how sure a position is, the model stores no uncertainty instead of zero.

In the code: `crates/estimator/src/place_errors.rs`.

## Up and down

The program guesses which direction is vertical.

**Problem.** The calculation measures from the camera. A model file needs a base with a vertical direction.

**In:** the directions of the cameras and the first axis. **Out:** the origin and the up direction.

1. A webcam usually stands level, so the vertical is square to the direction from left to right in its picture. Two
   cameras whose left-to-right directions differ by at least 17 degrees give the vertical. With one camera, the program
   takes the top of the picture.
2. If the first axis is close to this direction, the program takes the axis as the vertical. With two cameras, close
   means within 15 degrees. With one camera, the axis may lean up to 60 degrees toward or away from the camera, because
   a camera often looks down at the machine, but only 15 degrees to the side.
3. The origin is on the axis of the first joint.

**When it fails.** With one camera and a first joint that lies flat, "up" is only the top of the picture. If the camera
looks down steeply, the model is tilted.

**Files:** `crates/estimator/src/upright.rs`, `crates/estimator/src/result.rs`

## The shape of the links

The model gives each part a simple rounded shape.

The program knows a link only from the points on it. It draws rounded bars (capsules) from the joint of the link to
each next joint, or toward its points if no joint follows. The radius of a bar is the median distance of the points
from the line through the bar. The real part can be thicker, or have another shape.

A separate method finds [the solid shape of each part](body-shapes.md) from the pictures: a closed surface of triangles
and a few capsules around it. The model can hold both for each part. The learning run does not make them yet.

**Files:** `crates/estimator/src/result.rs`, `crates/mechanism/src/body.rs`

## The files

You can save the model in three formats. Each row is one format.

| File | For | What it can hold |
|---|---|---|
| Own format (JSON) | This program | Everything: links, joints, motors, loops, limits, uncertainties, cameras, solid shapes, estimated weights |
| URDF, a common file for robots | Other robot programs | A machine with a size and without closed loops |
| MJCF | The simulator MuJoCo | A machine with a size, also with closed loops and with several motors on one joint |

**Own format.** When the program reads a file, it checks that every link has one carrier and that no joint carries
itself in a circle. It also checks that each solid shape is whole. A file without solid shapes reads as before.

**Weights.** After the [weights are measured](part-weights.md), all three formats hold the estimated weight, center and
moments of inertia of each part. The two robot formats have a comment beside each weight, because it is an estimate.

**URDF.** This format has no capsules, so each one becomes a cylinder with a ball at each end. A part with a solid shape
shows its surface, and its capsules are for contact. The surface is in a mesh file of its own (STL, in meters). The mesh
files must stay in the same folder as the URDF file:

- The window saves one ZIP file with all of them. Unpack it first.
- The command `export arm.urdf` writes `arm_link_1.stl` and so on beside `arm.urdf`.

A URDF file cannot say which parts may overlap. The capsules of neighbors do, so turn off the contact of the robot with
itself in the other program.

The program refuses a machine in two cases:

- "Give one length of the machine first. A robot file needs real sizes."
- "A robot file cannot describe a closed loop of links."

**MJCF.** A pin that closes a loop becomes a connection between two places. A part with a solid shape shows its surface,
which is inside the file, and its capsules are for contact. Parts without a solid shape have no contact, because their
bars are only rough. Some pairs of parts have no contact with each other: parts that share a joint or a pin, and parts
whose capsules overlap at the start pose or while one joint turns alone. MuJoCo would push such parts apart. In a test
with three arms, these were 14 or 15 of all 15 pairs, so the capsules mostly serve for contact with other things.
Joint ranges that are not known have no limit in the file. A value that is not learned has a comment that says why.
`scripts/check_mjcf.py` loads such a file in MuJoCo and tests it.

**Files:** `crates/mechanism/src/format.rs`, `crates/mechanism/src/graph.rs`, `crates/mechanism/src/urdf.rs`,
`crates/mechanism/src/stl.rs`, `crates/mechanism/src/mjcf.rs`, `crates/mechanism/src/mjcf/solid.rs`,
`crates/mechanism/src/weight.rs`, `crates/workbench/src/archive.rs`, `crates/cli/src/export.rs`

Next: [planning a move](planning.md).
