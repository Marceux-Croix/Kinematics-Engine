# The solid shape of each part

This finds the real shape of each part of the machine from the pictures: a closed surface instead of a simple bar. The
program needs it to know when two parts would touch.

- A **link** or **part** is a rigid piece between two joints.
- The **outline** of a picture says for each pixel whether the machine is there.
- A **cube** is a small block of space. The shape is made of many cubes.

```mermaid
flowchart LR
  A[Small pictures] --> B[Background]
  B --> C[Outlines]
  C --> D[Carve cubes]
  D --> E[Surface]
  D --> F[Capsules]
```

The idea is that of a sculptor. Each part starts as a block that is too large. Where a camera sees the wall behind a
place, the place is empty, so its cube goes. The part turns between the pictures, so one camera sees it from many
sides. Other parts move against this part, so their material goes too.

An error must be on the safe side. A shape that is a little too large costs some space. A shape that misses real
material lets the machine hit itself. So a pixel that is not clear removes nothing.

## The background

This makes the picture that the camera would take without the machine.

**Problem.** The machine is in every picture, and nobody takes it away.

**In:** all pictures of one camera that did not move, the joint positions, and the learned model. **Out:** the usual
brightness of each pixel, or "not known".

1. Each picture is made smaller by a whole number, until it is at most 960 pixels wide. At most 300 pictures are kept.
   When there are more, one of the two pictures with the most similar positions goes.
2. The learned model says where the machine is in each picture. Everything near its bars counts as covered.
3. For each pixel, the program takes the pictures in which the pixel is not covered, and finds the most common
   brightness.
4. The pixel is not known when fewer than 5 pictures are left, or when fewer than 60% of them agree. A film on a screen
   gives such pixels.

**Files:** `crates/body/src/album.rs`, `background.rs`

## The outlines

This splits each picture into three kinds of pixels: machine, free, and unknown.

**Problem.** A shadow changes the picture too, and a gray part can be as bright as the gray wall behind it.

**In:** a small picture and the background. **Out:** one mark for each pixel.

Each row is one rule. The first rule that fits decides.

| What the picture shows | Mark |
|---|---|
| The background is not known | Unknown |
| The usual brightness, but the pattern of the background is missing | Unknown |
| The usual brightness | Free |
| Darker, with the same pattern: a shadow | Free |
| Darker and even, on a background without a pattern: a shadow or a dark part | Unknown |
| A clear difference | Machine |
| A small difference | Unknown |

Then narrow free gaps and small free islands become unknown, because a part can look like the background in some
places. A true gap of this size, for example between two fingers, is lost.

The marks are stored as runs of equal marks, so 600 outlines need only a few megabytes.

**Files:** `crates/body/src/outline.rs`, `mask.rs`

## Carving

This removes each cube that enough pictures see through.

**Problem.** The learned joints are a little wrong, so a part is not exactly where the model puts it. And the base of
the machine never moves, so it looks like background, but it can hide a part.

**In:** all outlines and the model. **Out:** the cubes of each part.

1. **Start.** The block reaches from the followed points and the joints of the part 6% of the machine's size to all
   sides.
2. **Select looks.** Pictures count for a part only when they show it from different sides. Two looks differ when the
   part turned by 3 degrees or moved by 2% of the machine's size.
3. **How far does a free pixel look?** Where the machine once covered a pixel, the still thing there is farther away
   than the machine was. So a free pixel proves only that the space up to this depth is empty. A pixel that the machine
   never covered proves nothing. This protects a part behind the base or behind a thing on the desk.
4. **Learn the margin.** The followed points are surely on the part. The program measures how far the outlines put
   them into the free area. A cube must be at least 2 pixels farther inside the free area than 99% of these looks.
5. **Vote.** A cube goes when at least 4 looks see through it. If the points of the part often look free too, more looks
   must agree.
6. **Clean.** Separate crumbs go. Holes that are closed on all sides are filled.

**Files:** `crates/body/src/region.rs`, `views.rs`, `behind.rs`, `look.rs`, `trust.rs`, `carve.rs`, `solid.rs`

## The surface and the capsules

This turns the cubes into shapes that other steps can use quickly.

**In:** the cubes of a part. **Out:** a closed surface with at most 2000 triangles, and at most 12 capsules (bars with
round ends).

1. A net of triangles goes around the cubes. It is smoothed, but it never passes the middle of a cube.
2. Triangles are joined until 2000 are left.
3. If the middle of a cube is now outside, the nearest corners move out until it is inside.
4. For the capsules, the cubes are cut in two again and again, where this saves the most empty space. Each cube is whole
   inside one capsule.

Each triangle also says whether a camera saw past the part there. Where no camera looked, the surface only marks the end
of the block, and the real part can be much smaller.

**Files:** `crates/body/src/net.rs`, `simplify.rs`, `enclose.rs`, `surface.rs`, `cover.rs`

## The constants

Each row is one number in the code and the reason for it. "Size" is the length of the stretched machine.

| Constant | Value | Reason |
|---|---|---|
| Width of the small pictures | At most 960 pixels | One pixel is then about 0.2% of the size, less than the errors of the model |
| Most pictures | 300 for each camera | They need 156 MB. More pictures repeat the same views |
| Same brightness | 6 steps | Twice the usual noise |
| Free, least change | 4 steps, or 1.2 times the noise | The averages of 9 pixels stay below it |
| Machine, least change | 10 steps, or 3 times the noise | Compression alone does not reach it |
| Narrow gap | 1.2% of the picture width | A band where a round part is as bright as the wall is narrower |
| Side of a cube | 1/200 of the size | Finer cubes take longer and are finer than the pictures |
| Block past the points | 6% of the size | Points lie only on the sides that a camera saw. With 5%, the first part of the SO-101 lost 1% |
| Least margin | 2 pixels | Autofocus moves the edges by up to 1 pixel. With 1 pixel and 3 votes, one part of the CR10 lost 5% of its surface |
| Thickness behind the middle of a part | 3% of the size | The still thing behind a part is behind its back |
| Votes | 4 | Up to three wrong outlines remove nothing |

## Measured results

The test compares the shapes with the true meshes of three simulated arms. No run used a real machine. The model is the
true one with followed points that are 0.4 pixels wrong, and with the last three axes tilted. The webcam has the usual
faults, but its lens and place in the model are exact, which they are not in a real run. Each run has 120 positions and
pictures 1280 pixels wide, except the last one, with 250 positions and 1920 pixels.

Each shape has three numbers. **Inside** is the share of the true surface inside the shape; the goal is 98%. The other
two say how far the surface of the shape is from the true surface: the median and the 95% value, in percent of the
arm's length. All numbers are the means of the six moving parts.

| Arm, background, webcams, tilt | New surface | New capsules | Bars of the model |
|---|---|---|---|
| SO-101, plain, 1, 0 degrees | 100.0% inside, 2.9, 6.8 | 100.0% inside, 5.6, 9.4 | 57.4% inside, 3.4, 5.9 |
| SO-101, plain, 1, 2 degrees | 100.0% inside, 3.0, 6.7 | 100.0% inside, 5.5, 9.6 | 57.3% inside, 3.4, 5.9 |
| SO-101, plain, 2, 2 degrees | 99.9% inside, 2.4, 6.6 | 100.0% inside, 4.8, 8.8 | 55.6% inside, 3.2, 5.8 |
| SO-101, arm-colored, 1, 1 degrees | 99.8% inside, 3.7, 7.1 | 100.0% inside, 6.5, 10.1 | 57.4% inside, 3.4, 5.8 |
| TM12, plain, 1, 2 degrees | 100.0% inside, 3.2, 7.6 | 100.0% inside, 5.2, 9.7 | 34.6% inside, 2.6, 7.0 |
| TM12, plain, 2, 2 degrees | 100.0% inside, 3.0, 7.4 | 100.0% inside, 4.8, 9.6 | 34.9% inside, 2.6, 7.0 |
| TM12, arm-colored, 1, 1 degrees | 100.0% inside, 3.5, 7.6 | 100.0% inside, 5.5, 10.1 | 34.7% inside, 2.6, 7.0 |
| CR10, plain, 1, 2 degrees | 100.0% inside, 3.3, 7.8 | 100.0% inside, 5.4, 10.3 | 33.3% inside, 3.2, 7.9 |
| CR10, arm-colored, 1, 1 degrees | 100.0% inside, 3.4, 7.9 | 100.0% inside, 5.6, 10.6 | 33.4% inside, 3.3, 7.9 |
| CR10, posters, 2, 1 degrees | 100.0% inside, 3.3, 7.7 | 100.0% inside, 5.2, 10.2 | 34.4% inside, 3.2, 7.7 |

The bars of the model hold only a third to a little more than half of the true surface, so a contact
check with them is not safe. They are often closer to the true surface than the new shapes, because they lie mostly
inside the part.

The new shapes are too large in three places:

- The first part turns only about the upright axis, and the base hides much of it. Its surface is mostly the end of the
  block, about 6% of the arm's length too far out.
- The second part of the two large arms is up to 13% of the arm's length too far out at one end. The cameras see
  the parts near the base from the fewest sides.
- Near a joint, a part also gets some material of its neighbor. So the shapes of neighbors, and perhaps of the
  next part but one, can overlap at positions that the machine has already taken. A contact check must leave
  out pairs that touch at such positions.

**Time.** The work uses at most four processors. While the computer was busy with other work, 120 pictures took 10 to
16 seconds, and 500 pictures of two webcams with 1920 pixels took 83 seconds. With less other work, 120 pictures took 4
to 6 seconds.

`cargo run --release -p body --example body_trial -- so101 plain 1 1280 120 2 3` repeats one row.

## When it fails

Each row is one case and what happens.

| Case | What happens |
|---|---|
| The base of the machine | It never moves, so it gets no shape |
| A part with fewer than 4 points, or behind a joint that is not learned | It keeps the bars of the model |
| A webcam lens or place that is a little wrong | Not tested. The margin grows when the points show such an error |
| A side that no camera sees | The shape stays too large there, and is marked |
| Material that is round about a joint axis | It looks the same from both parts of the joint, so both get it |
| A film or a curtain behind the machine | These pixels are unknown and remove nothing, so the shape stays larger |
| The camera was moved | Its later pictures need an album of their own, as a new camera |

Next: [planning a move](planning.md).
