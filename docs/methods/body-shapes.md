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

1. **Start.** First the program removes the followed points that are far out (more than 4 times as far from the middle
   of their part as the usual point) and those that the pictures contradict, see below. The block then reaches from the
   other points and the joints of the part 9% of the machine's size to all sides.
2. **Select looks.** Pictures count for a part only when they show it from different sides. Two looks differ when the
   part turned by 3 degrees or moved by 2% of the machine's size.
3. **How far does a free pixel look?** Where the machine once covered a pixel, the still thing there is farther away
   than the machine was. So a free pixel proves only that the space up to this depth is empty. A pixel that the machine
   never covered proves nothing. This protects a part behind the base or behind a thing on the desk.
4. **Learn the margin.** The followed points are surely on the part. The program measures how far the outlines put them
   into the free area. A cube must be at least 2 pixels farther inside the free area than 99% of these looks. This
   margin is never more than 20 pixels.
5. **Vote.** A cube goes when at least 4 looks see through it. If the points of the part often look free too, more looks
   must agree.
6. **Clean.** Separate crumbs go. Holes that are closed on all sides are filled.

**Wrong points.** A followed point can be given to the wrong part. While only the first joint turns, a point of the
forearm moves like a point of the first part, and a still point on the axis of a joint does not move at all. A point of
a part is on the machine in every picture. So a point that is clearly free (more than 6 pixels inside the free area) in
more than a quarter of the pictures is removed. This rule needs at least 5 pictures that tell something about the point.
Here the depth of step 3 does not count. When a part loses more than one point in ten, it loses all of them, because the
pictures cannot show all wrong ones. It then gets no shape and keeps its bars.

**Files:** `crates/body/src/standing.rs`, `region.rs`, `views.rs`, `behind.rs`, `look.rs`, `trust.rs`, `carve.rs`, `solid.rs`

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
| Free, least change | 4 steps, or 1.2 times the noise, the larger one | The averages of 9 pixels stay below it |
| Machine, least change | 10 steps, or 3 times the noise, the larger one | Compression alone does not reach it |
| Narrow gap | 1.2% of the picture width | A band where a round part is as bright as the wall is narrower |
| Side of a cube | 1/200 of the size | Finer cubes take longer and are finer than the pictures |
| Block past the points | 9% of the size | Points lie only on the sides that a camera saw. With 6%, parts lost up to 38% of their surface after a complete learning run |
| Point clearly free | 6 pixels | The learned joints are a little wrong, so a true point at an edge can fall just outside the outline |
| Most free pictures of a point | 25% | In four learning runs, 2 of 1285 points of the other parts were free more often, and the removed points of the first part were free in 43% to 61% |
| Wrong points before a part loses all | 1 in 10 | In the same runs, the first part lost 17% and 33% when its points were mixed, the other parts at most 4% |
| Least margin | 2 pixels | Autofocus moves the edges by up to 1 pixel. With 1 pixel and 3 votes, one part of the CR10 lost 5% of its surface |
| Thickness behind the middle of a part | 3% of the size | The still thing behind a part is behind its back |
| Votes | 4 | Up to three wrong outlines remove nothing |

## Measured results

The test compares the shapes with the true meshes of three simulated arms. No run used a real machine. The model is the
true one with followed points that are 0.4 pixels wrong, and with the last three axes tilted. The webcam has the usual
faults, but its lens and place in the model are exact, which they are not in a real run. Each run has 120
positions and pictures 1280 pixels wide.
[Complete learning runs](#measured-after-a-complete-learning-run) give worse shapes.

Each shape has three numbers. **Inside** is the share of the true surface inside the shape; the goal is 98%. The other
two say how far the surface of the shape is from the true surface: the median and the 95% value, in percent of the
arm's length. All numbers are the means of the six moving parts.

| Arm, background, webcams, tilt | New surface | New capsules | Bars of the model |
|---|---|---|---|
| SO-101, plain, 1, 0 degrees | 100.0% inside, 4.2, 10.0 | 100.0% inside, 6.8, 12.8 | 57.4% inside, 3.4, 5.9 |
| SO-101, plain, 1, 2 degrees | 100.0% inside, 4.3, 9.8 | 100.0% inside, 6.9, 12.9 | 57.3% inside, 3.4, 5.9 |
| SO-101, plain, 2, 2 degrees | 100.0% inside, 3.5, 9.6 | 100.0% inside, 5.9, 12.1 | 55.6% inside, 3.2, 5.8 |
| SO-101, arm-colored, 1, 1 degrees | 99.9% inside, 5.2, 11.1 | 100.0% inside, 7.7, 13.5 | 57.4% inside, 3.4, 5.8 |
| TM12, plain, 1, 2 degrees | 100.0% inside, 4.5, 10.2 | 100.0% inside, 6.6, 12.3 | 34.6% inside, 2.6, 7.0 |
| TM12, plain, 2, 2 degrees | 100.0% inside, 4.2, 10.2 | 100.0% inside, 5.8, 11.4 | 34.9% inside, 2.6, 7.0 |
| TM12, arm-colored, 1, 1 degrees | 100.0% inside, 4.6, 10.2 | 100.0% inside, 6.9, 12.6 | 34.7% inside, 2.6, 7.0 |
| CR10, plain, 1, 2 degrees | 100.0% inside, 4.8, 10.4 | 100.0% inside, 6.7, 13.0 | 33.3% inside, 3.2, 7.9 |
| CR10, arm-colored, 1, 1 degrees | 100.0% inside, 4.9, 10.5 | 100.0% inside, 6.8, 13.1 | 33.4% inside, 3.3, 7.9 |

The bars of the model hold only a third to a little more than half of the true surface, so a contact
check with them is not safe. They are often closer to the true surface than the new shapes, because they lie mostly
inside the part.

The new shapes are too large in three places:

- The first part turns only about the upright axis, and the base hides much of it. Its surface is mostly the end of the
  block.
- Sides that few cameras see stay near the end of the block, mostly at the parts near the base.
- Near a joint, a part also gets some material of its neighbor. So the shapes of neighbors, and perhaps of the
  next part but one, can overlap at positions that the machine has already taken. The contact check allows for this.

The block now reaches 9% past the points, not 6%. Here this costs size: the median distance of the surface rose from
2.4% to 3.7% to between 3.5% and 5.2%.

**Time.** The work uses at most four processors. While the computer was busy with other work, 120 pictures took 10 to
16 seconds, and 500 pictures of two webcams with 1920 pixels took 83 seconds. With less other work, 120 pictures took 4
to 6 seconds.

`cargo run --release -p body --example body_trial -- so101 plain 1 1280 120 2 3` repeats one row.

## Measured after a complete learning run

Here the simulated arm learned itself first, with one or two webcams 1920 pixels wide and the neural tracker. So the
joints, the lens and the place of the webcam have the errors of a real run. No run used a real machine.

A learned model has its own unit of length and its own frames. The test finds them again from the followed points:

1. A followed point shows a place on the true surface in each picture. Places that agree in at least 3 of 12 pictures
   count.
2. The middle ratio of true to learned distances gives the unit of length.
3. Each part is moved to where most of its points agree. Points more than 3% of the arm's length away are left out,
   because they slipped.
4. A part with fewer than 8 good points is placed with the first picture of the first webcam.

The columns are as above. "Parts" is the number of parts that got a shape and count in the means.

| Arm, background, webcams | Parts | New surface | New capsules | Bars of the model |
|---|---|---|---|---|
| SO-101, carpet, 1 | 5 | 86.9% inside, 3.4, 9.0 | 96.6% inside, 6.0, 11.6 | 41.0% inside, 1.9, 6.6 |
| SO-101, bookshelf, 1 | 6 | 94.1% inside, 11.1, 21.3 | 95.9% inside, 12.4, 24.0 | 45.2% inside, 3.1, 9.6 |
| SO-101, carpet, 2 | 6 | 91.9% inside, 6.5, 14.6 | 94.6% inside, 9.0, 17.8 | 42.8% inside, 2.6, 8.7 |
| TM12, carpet, 1 | 6 | 92.8% inside, 4.8, 8.8 | 98.1% inside, 7.0, 10.9 | 33.5% inside, 1.3, 6.6 |
| TM12, bookshelf, 1 | 5 | 83.0% inside, 15.1, 25.8 | 91.7% inside, 17.4, 29.0 | 34.5% inside, 5.5, 15.0 |
| TM12, bookshelf, 2 | 6 | 99.8% inside, 13.2, 22.9 | 100.0% inside, 15.5, 26.9 | 33.2% inside, 3.9, 11.9 |
| CR10, carpet, 1 | 4 | 82.4% inside, 12.2, 21.2 | 92.3% inside, 14.5, 24.6 | 36.8% inside, 5.2, 13.2 |
| CR10, bookshelf, 1 | 4 | 98.5% inside, 17.8, 35.0 | 100.0% inside, 20.4, 38.0 | 48.3% inside, 6.1, 15.1 |
| CR10, carpet, 2 | 5 | 98.1% inside, 12.3, 20.5 | 100.0% inside, 15.0, 25.1 | 31.3% inside, 4.6, 12.6 |

**The shapes were clearly worse than with the true webcam.** The table above was made with a block of 6% and with all
followed points. Only three of the nine runs reached the goal of 98% for the surface. There were two causes:

- **The first part was far too large** in seven of the eight runs in which it got a shape, with a median distance of
  24% to 49% of the arm's length. Many of its followed points were not on it. They were near the second and third part
  at the reference position, or free in the pictures after other joints moved. The pictures hardly ever carve the first
  part, so its shape was the block around all these points.
- **Material was missing** from 9 of the 39 other parts, down to 62% inside. The block was too small. Without any
  carving, the parts that were checked missed the same surface, so the pictures did not cut it away.

The last joint of the CR10 was not found in any run, and in two runs the one before it stayed in doubt, so the parts
behind them got no shape. The tip of the CR10 was wrong by up to 2.3% of its reach, and that of the other arms by at
most 0.4%.

### With the point check and the larger block

Six of the runs were repeated. Each row compares the old and the new rules on the outlines of the same run. The numbers
are the columns of the table above, as old → new.

| Arm, background, webcams | Parts | Inside, surface | Median distance | 95% distance | Lowest part, inside |
|---|---|---|---|---|---|
| SO-101, carpet, 1 | 5 → 5 | 87.1% → 99.4% | 3.3 → 5.1 | 9.1 → 11.7 | 62.5% → 98.4% |
| SO-101, carpet, 2 | 6 → 5 | 91.9% → 100.0% | 6.5 → 5.1 | 14.5 → 13.0 | 52.0% → 100.0% |
| SO-101, bookshelf, 1 | 6 → 5 | 90.8% → 98.2% | 11.2 → 7.6 | 22.2 → 14.0 | 61.1% → 91.5% |
| TM12, carpet, 1 | 6 → 6 | 92.8% → 100.0% | 4.8 → 7.8 | 8.7 → 12.2 | 82.3% → 100.0% |
| TM12, bookshelf, 2 | 6 → 5 | 99.2% → 100.0% | 14.7 → 8.9 | 23.1 → 15.5 | 95.2% → 100.0% |
| CR10, carpet, 1 | 4 → 4 | 82.0% → 87.5% | 12.0 → 12.1 | 21.1 → 23.2 | 29.9% → 49.9% |

- Where a part count fell, the first part lost its shape and keeps its bars.
- The first part of the CR10 stays wrong: 50% inside and a median distance of 27%. Its wrong points were not clearly
  free often enough. The test places this part with the first picture, which is about 8% off for all parts of this run,
  so the numbers for it are not exact.
- The third part of the SO-101 in front of the bookshelf stays below the goal, with 91.5% inside.
- Without wrong points, the larger block makes a shape larger, see the two runs with a carpet and one webcam.

The contact check was also run with the old and the new shapes, with 600 random positions, the positions close to
their contacts, and 20 planned ways. The counts are for the bars and shapes together, as old → new.

| Arm, background, webcams | Random: missed | Random: refused | Close: missed | Close: refused | Ways found |
|---|---|---|---|---|---|
| SO-101, carpet, 1 | 7 → 1 of 78 | 48 → 110 of 522 | 35 → 6 of 78 | 40 → 68 of 78 | 5 → 9 of 20 |
| SO-101, carpet, 2 | 7 → 3 of 78 | 100 → 94 of 522 | 28 → 11 of 78 | 46 → 61 of 78 | 8 → 9 of 20 |
| SO-101, bookshelf, 1 | 3 → 0 of 78 | 124 → 274 of 522 | 9 → 0 of 78 | 64 → 78 of 78 | 1 → 0 of 20 |
| TM12, carpet, 1 | 0 → 0 of 114 | 232 → 284 of 486 | 8 → 6 of 114 | 102 → 107 of 114 | 1 → 2 of 20 |
| TM12, bookshelf, 2 | 8 → 3 of 114 | 235 → 320 of 486 | 20 → 8 of 114 | 92 → 105 of 114 | 0 → 0 of 20 |
| CR10, carpet, 1 | 20 → 20 of 62 | 222 → 197 of 538 | 24 → 24 of 62 | 36 → 35 of 62 | 1 → 0 of 20 |

The check misses fewer contacts, but it mostly refuses more free positions.

`SHAPES=<folder>` before the command of the scene trial builds the shapes and keeps the learned model in that folder.

**Files:** `crates/learner/examples/scene_trial/shapes.rs`, `true_places.rs`

## The shapes in the contact check

The model can hold the surface and the capsules of each part. The [planner](planning.md#check-for-collisions) then
checks them in addition to the bars of the model.

**Problem.** The shapes are too large, by an amount that differs from part to part. So two shapes can overlap at a
position where the real parts do not touch.

**The rule.** A position is free only when both checks say so:

1. The bars, with the same rule as before. So a solid shape can never make the check less strict.
2. The solid shapes. The program looks at the start pose and at each joint turned alone over its range. The machine was
   there while it learned, so an overlap there is an error of the shapes. Two parts that overlapped there may overlap
   as deep as they did, at every place of the two parts, and one **clearance** deeper. The clearance is a small free
   space, 1% of the summed distances between the joints. Parts that did not overlap there must stay apart. The least gap
   is 3 clearances, or half of the smallest gap seen there if that is less. Two parts that share a joint or a pin are
   not compared.

The search for the joint limits uses the bars alone. It is slow and stops at the first resistance, and shapes that are
too large would end it early.

**Measurement.** It was made in simulation only. The true contact comes from the meshes of the arms. "Random" are
random positions in the joint ranges. "Close" are pairs of positions just before and just after a true contact.
**Missed** means that the check says free, but two parts touch. **Refused** means that the check says no, but nothing
touches. Each cell gives the count with bars only, then the count with bars and solid shapes. In this table the place of
the webcam is known exactly.

| Arm, webcams, tilt | Random: missed | Random: refused | Close: missed | Close: refused |
|---|---|---|---|---|
| SO-101, 1, 1 degrees | 18 → 9 of 42 | 4 → 8 of 358 | 33 → 28 of 42 | 8 → 12 of 42 |
| TM12, 1, 1 degrees | 7 → 6 of 86 | 111 → 112 of 314 | 13 → 12 of 86 | 68 → 71 of 86 |
| CR10, 1, 1 degrees | 28 → 25 of 52 | 11 → 27 of 348 | 36 → 35 of 52 | 10 → 10 of 52 |
| SO-101, 1, 2 degrees | 36 → 22 of 62 | 7 → 12 of 538 | 49 → 45 of 62 | 10 → 17 of 62 |
| TM12, 1, 2 degrees | 29 → 29 of 157 | 74 → 75 of 443 | 55 → 53 of 157 | 85 → 88 of 157 |
| CR10, 1, 2 degrees | 26 → 25 of 69 | 136 → 137 of 531 | 25 → 24 of 69 | 44 → 44 of 69 |
| SO-101, 2, 1 degrees | 34 → 30 of 70 | 7 → 10 of 530 | 56 → 52 of 70 | 11 → 14 of 70 |
| TM12, 2, 1 degrees | 12 → 12 of 176 | 177 → 178 of 424 | 15 → 15 of 176 | 153 → 154 of 176 |
| CR10, 2, 1 degrees | 33 → 31 of 100 | 110 → 112 of 500 | 33 → 32 of 100 | 68 → 69 of 100 |

The solid shapes never missed more contacts than the bars. The gain is clear for the SO-101 and very small for the two
large arms. **The check still misses many true contacts**, up to 48% at random positions, so the [safety
process](safety-process.md) must stay on.

### After a complete learning run

The models are the nine of the [table above](#measured-after-a-complete-learning-run). The test first turns each joint
alone, as the program does to find its limits. Then it takes 600 random positions for each of two seeds, and asks the
planner for a way between 60 pairs of random positions that are truly free. The positions lie in the true joint ranges,
at most 3 radians from the start.

"Choice" are the three models with one webcam and the carpet. They were used to compare the rules, with other seeds.
The other six models are "new". One new model (SO-101, bookshelf, 1 webcam) is not fully independent for the rule in
use: the idea came after a look at it with another seed.

| Rule | Models | Random: missed | Random: refused | Close: missed | Close: refused | Ways found |
|---|---|---|---|---|---|---|
| Bars only | Choice | 116 of 507 | 584 of 3093 | 209 of 507 | 274 of 507 | 130 of 360 |
| Bars only | New | 229 of 1014 | 1542 of 6186 | 405 of 1014 | 596 of 1014 | 186 of 720 |
| **In use: bars and shapes** | Choice | 96 of 507 | 699 of 3093 | 191 of 507 | 301 of 507 | 128 of 360 |
| **In use: bars and shapes** | New | 168 of 1014 | 1764 of 6186 | 349 of 1014 | 651 of 1014 | 170 of 720 |
| D: at most 8% overlap | Choice | 55 of 507 | 2043 of 3093 | 88 of 507 | 417 of 507 | 6 of 360 |
| D: at most 8% overlap | New | 60 of 1014 | 4268 of 6186 | 106 of 1014 | 909 of 1014 | 3 of 720 |
| A: limits from visited positions, shapes | Choice | 4 of 507 | 2143 of 3093 | 28 of 507 | 461 of 507 | 5 of 360 |
| A: limits from visited positions, shapes | New | 23 of 1014 | 4849 of 6186 | 40 of 1014 | 967 of 1014 | 2 of 720 |
| B: limits from visited positions, bars only | Choice | 55 of 507 | 1377 of 3093 | 115 of 507 | 376 of 507 | 40 of 360 |
| B: limits from visited positions, bars only | New | 56 of 1014 | 4026 of 6186 | 113 of 1014 | 888 of 1014 | 39 of 720 |

The rule in use misses 27% fewer contacts than the bars at new random positions, and the planner finds nearly as many
ways. The other rules were tried and are not in use, because they leave almost no room to move:

- **D.** Each two capsules may overlap by at most 8% of the machine's size, or a little more than they did while one
  joint turned alone. It misses far fewer contacts, but the planner found only 9 of 1080 ways.
- **A and B.** The machine rested at 200 to 570 positions while it learned, and no parts touched there. So two capsules
  may overlap as deep as they did at these positions, and 2% of the machine's size more. While the machine learns, most
  joints turn by only about 26 degrees to each side, so the visited positions say nothing about most others. Visited
  positions added to the rule in use changed almost nothing.

For the two large arms, the bars alone already refuse many free positions, and the planner found a way for only 3% to
18% of the pairs. No way that the planner found went through a true contact.

`cargo run --release -p body --example learned_trial -- <file> 21 600 60 4` repeats the first two rules for one model.

The base has no shape, so contact with it is not checked and not counted here. The height of the floor is compared with
the bars only, because the program learned this height with them.

`cargo run --release -p body --example contact_trial -- so101 1 1 1 400` repeats one row.

**Files:** `crates/body/src/attach.rs`, `crates/mechanism/src/body.rs`, `crates/motion/src/shapes.rs`

## When it fails

Each row is one case and what happens.

| Case | What happens |
|---|---|
| The base of the machine | It never moves, so it gets no shape |
| A followed point far away, by an error | With a solid shape, it still gets a capsule. The check becomes too strict |
| A part with fewer than 4 points, or behind a joint that is not learned | It keeps the bars of the model |
| A webcam lens or place that is a little wrong | The shapes get worse, see [the measurement](#measured-after-a-complete-learning-run). The margin grows when the points show such an error |
| Followed points that are not on their part | Points that the pictures contradict are removed, and a part with many of them keeps its bars. Wrong points that are never clearly free stay, and the shape then reaches far past the part |
| A side that no camera sees | The shape stays too large there, and is marked |
| Material that is round about a joint axis | It looks the same from both parts of the joint, so both get it |
| A film or a curtain behind the machine | These pixels are unknown and remove nothing, so the shape stays larger |
| The camera was moved | Its later pictures need an album of their own, as a new camera |

Next: [planning a move](planning.md).
