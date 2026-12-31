# Following points

The program watches small spots on the machine, such as a corner of a label, and finds the same spots in every picture.
That is how it sees what moves. The result is a list with, for each spot (a **point**), its place in each picture, or
"not seen".

A **pixel** is one dot of the picture. All sizes in pixels refer to the full picture, unless the text says otherwise.
Brightness goes from 0 to 255.

```mermaid
flowchart LR
  A[Stand still] --> B[Average pictures]
  B --> C[Find the machine]
  C --> D[Select points]
  D --> E[Neural network]
  E --> F[Make places exact]
  F --> G[Remove picture drift]
  G --> H[Correct with the answer]
```

## Stand still, then take pictures

The program takes pictures only when nothing moves.

**Problem.** A cheap webcam blurs a machine that moves, and its pictures are noisy.

**In:** the wanted motor positions. **Out:** one gray picture for each camera, and the motor positions.

1. The program first moves every motor to 2.9 degrees (0.05 radians) below its goal, and then up to the goal. Loose
   gears then always rest on the same side. The short swings that only
   [find the machine](#find-the-machine-in-the-picture) go straight to their goal.
2. It reads the motors every 20 milliseconds. The machine is still when no reading changes by more than 0.011 degrees (0.0002 radians),
   8 times in a row.
3. It takes 4 pictures with each camera and averages them. All cameras look at the same time.
4. It turns color into brightness: 0.30 of red, 0.59 of green and 0.11 of blue.

Each row is one way this can fail.

| When it fails | What the program does |
|---|---|
| A motor still moves after 500 readings (10 seconds) | Learning ends: "motor ... did not come to rest" |
| A motor stands 1.7 degrees (0.03 radians) or more from its goal | Something holds it. The program waits half a second and tries again, up to 170 times. This gives a person about two minutes. Then learning ends: "the machine was held for too long" |

**Files:** `crates/learner/src/look.rs`, `crates/vision/src/gray.rs`

## Find the machine in the picture

This step marks the pixels that belong to the machine, by checking what changes when a motor moves.

**Problem.** At the start, the program does not know which part of the picture is the machine.

**In:** the first picture, and two pictures for each motor: turned one way, and turned the other way. **Out:** a yes or
no for each pixel.

1. **Hide what changes by itself.** The program compares pictures of the same machine position that it took at different
   times. Where they differ, for example at a screen, it puts back the first picture, with a border of 3 pixels.
2. **Compare the two swings of each motor.** A pixel belongs to the machine when both pictures differ there from the
   first picture. A spot on a moving part changes both times, because the part leaves it both times. A spot on the wall
   usually changes only when a part covers it.
3. **Ignore small shifts.** A pixel differs only when it is more than 14 steps brighter than the brightest of itself and
   the pixels around it in the first picture, or more than 14 steps darker than the darkest. Focus changes shift the
   picture a little. In a picture up to 1280 pixels wide, this rule looks 1 pixel to each side and ignores a shift of
   one pixel. In a wider picture it looks farther: 2 pixels at 1920 pixels wide.
4. **Give each pixel an owner.** The owner is the motor that changes the fewest pixels, among all motors that change
   this pixel. On an arm this is the joint (a place where two parts move against each other) nearest to the spot. A
   motor that changes fewer than 40 pixels gets none.

**When it fails.** A part that moves less than a pixel, or that has the color of the wall, is not found. It then gets no
points, and its joint is not learned ([checks](checks.md)).

**Files:** `crates/learner/src/by_itself.rs`, `crates/vision/src/change.rs`, `crates/vision/src/on_machine.rs`,
`crates/vision/src/owners.rs`

## Select points

This step picks spots that are easy to find again.

**Problem.** Some spots are easy to find again and some are not. A straight edge looks the same all along its length. A
corner does not.

**In:** the first picture and the pixels of the machine. **Out:** a list of points.

**Clear points.** The program looks at a window of 9 × 9 pixels around each pixel and adds up how the brightness
changes, sideways ($d_x$) and up and down ($d_y$). The strength of the spot is the change in its *weaker* direction. The formula gives this strength, so that the program
can rank spots:

$$
s = \tfrac12\left(a + c - \sqrt{(a - c)^2 + 4b^2}\right),\qquad a=\sum d_x^2,\; b=\sum d_x d_y,\; c=\sum d_y^2
$$

- $a$, $c$: the sums of the squared changes sideways and up and down.
- $b$: the sum of the products of the two changes.
- $s$: the strength. It is large only when the brightness changes in both directions, as at a corner. It is near zero on
  a plain surface and on a straight edge.

In words: a spot is strong only if the picture changes both sideways and up and down around it.

This is the test of Shi and Tomasi (1994). The program takes the strongest spots first.

**Spots that are not on the machine.** Two kinds of spots look good but do not move with the machine. The program leaves
them out:

- **A pattern that meets the outline.** Where the edge of the arm covers a stripe on the wall, there seems to be a
  corner. The program calculates the strength once more from the pixels of the machine alone, with a border of 1 pixel.
  This must be at least 10% of the full strength. The edge of the stripe is not on the machine, so it adds almost
  nothing.
- **Ground in the shadow.** When a part swings away, its shadow leaves too, and the ground gets brighter both times. So
  the ground seems to be on the machine. The program looks for the spot in the two pictures of its motor, close to its
  place in the first picture. If it is still there, only brighter or darker, it is not on the machine. "Still there"
  means less than 0.5 pixels away, plus 0.2% of the distance from the middle of the picture, because a change of focus
  moves it by that much. The likeness must be more than 0.85, where 1 is the same pattern.

Some ground still gets points: a place that is covered in both swings, or that is seen through a hole in the arm.
The [protection against bad points](calculation.md#protection-against-bad-points) deals with these.

**Plain points.** Small and smooth parts have few corners. For the neural network, the program adds spots there without
clear detail. It adds only as many as a part needs. A smooth surface shows only shading, so the place that the network
finds there slides when the part turns. All these places slide in a similar way, so more of them do not cancel the
error: they pull the whole answer to a wrong machine.

Each row is one setting of this step and why it has that value.

| Constant | Value | Reason |
|---|---|---|
| Most clear points | 260 for each camera | Limits the time |
| Distance between clear points | 7 pixels | Points close together tell the same thing |
| Weakest clear point | 1% of the strongest spot on or next to the machine | Weaker spots are mostly noise |
| Points wanted on each part, clear and plain together | 20, or 320 divided by the number of parts when that is less | A small part needs its own points, but plain ones slide |
| Distance between plain points | 11 pixels, or 6 on a part with too little room | Fills small parts |

**Files:** `crates/vision/src/corners.rs`, `crates/vision/src/points.rs`, `crates/vision/src/standing.rs`

## Find the points with a neural network

A **neural network** is a program that has learned from examples. This one finds each point again in new pictures,
even after the part has turned far.

**Problem.** When a part turns far, the area around a point looks different. A comparison of small patches then fails.

**In:** the first picture, the points in it, and the pictures of one move. **Out:** for each point and picture, a rough
place and a score from 0 to 1.

The program uses the network LocoTrack ([decision 0010](../decisions/0010-locotrack-follows-the-points.md)). It runs on
the processor and needs no graphics card. ONNX Runtime (a library that runs neural networks) runs its two model files.
Without that library, the program uses rten, an engine written in Rust that is built in
([comparison](../trials/tracker-comparison.md#without-a-library-from-microsoft-2026-12-30)).

1. The program shrinks each picture to 512 × 384 pixels.
2. The first model file (`features.onnx`) turns each small picture into a compressed description.
3. The second model file (`head.onnx`) looks at the first picture and pictures of the move together. It gives the
   place of each point in each picture. It looks at no more than 13 pictures at a time: the first, up to 8 new ones and
   up to 6 from before. A long move is done 8 new pictures at a time.
4. The network also gives two probabilities: that the point is hidden ($p_h$), and that the place is far off ($p_f$).
   The score is $(1-p_h)(1-p_f)$.

Each row is one range of the score and what the program does with such a point.

| Score | Meaning |
|---|---|
| Above 0.5 | The next step tries to [make the place exact](#make-the-places-exact). If it succeeds, the point is seen |
| Above 0.9 | The place counts even when the next step fails, with a **blur** of 2.5. This means that the calculation treats it as 2.5 times less exact |
| 0.5 or less | Not seen |

The network looks at 64 points at a time to limit the memory. It uses all processor cores but one, so that the control
of the motors stays on time. Each core works on its own picture. For the search of the points, at most two groups of 64
points run at the same time, because each needs more than 1 GB of memory. On four cores of a server, one simulated arm
learned itself in 7 minutes, with a peak of 4.9 GB. In later runs the peak was up to 5.6 GB.

**When it fails.** If the network stops with an error, no more points are seen, and learning ends with "the tracker
failed" and the reason. If its files are missing, the program uses the simple tracker and says so.

**Files:** `crates/neural/src/tracker.rs`, `crates/neural/src/model.rs`, `crates/neural/src/pool.rs`,
`crates/neural/src/shrink.rs`

## Make the places exact

The network's places are rough. This step sharpens each one to less than a pixel.

**Problem.** One pixel of the small picture covers 2.5 pixels of a picture that is 1280 pixels wide. The calculation
needs places that are exact to less than one pixel.

**In:** the first picture, the new picture and a rough place. **Out:** an exact place, or nothing.

The program takes the patch of 15 × 15 pixels around the point in the first picture and looks for it in the new one. It
changes the position and shape of the patch until both look alike. This is the method of Lucas and Kanade (1981). The formula says what "look alike" means: the program finds the place,
shape, contrast and brightness that make the two patches differ least.

$$
\min_{p,\,A,\,g,\,h}\ \sum_{o} w(o)\,\big(g\,I_1(p_1+o) + h - I_2(p + A\,o)\big)^2,\qquad w(o)=e^{-|o|^2/40}
$$

- $o$: a step from the middle of the patch to one of its pixels.
- $I_1$, $I_2$: the brightness in the first and in the new picture.
- $p_1$: the place of the point in the first picture. $p$: its place in the new picture, which is wanted.
- $A$: a 2 × 2 table that stretches and turns the patch, because the part may have turned.
- $g$, $h$: a change of contrast and brightness, because the light on the part changes.
- $w$: the weight. Pixels near the middle count more.

The program starts in a smaller copy of the picture, and then goes on in the full one. The table $A$ changes only in the
full picture. It stops after 20 steps, or when a step moves the place by less than 0.003 pixels.

A place is dropped in these cases:

- The two patches are not alike enough. The likeness goes up to 1 and must be more than 0.80. It ignores brightness and
  contrast.
- The exact place is 5 pixels or more from the rough one.
- The point no longer moves with its neighbors. Of its nearest 7 neighbors within 60 pixels, at least 2 must keep their
  distance to it, to within 25% plus 1.5 pixels. A point with fewer than 4 such neighbors is not judged this way.

Plain points skip this step, because the nearest edge would pull them to a wrong place. A plain point counts only with a
score above 0.9, and it has the blur of 2.5.

**Files:** `crates/vision/src/flow.rs`, `crates/vision/src/sharpen.rs`, `crates/vision/src/neighbors.rs`

## Correct the places with the answer

As soon as the program has a first answer (a calculated machine), it looks for each clear point again, with the help of
this answer.

**Problem.** On a corner or near an edge, a wrong stretch and a wrong place of the patch can look as good as the right
ones. The error is similar in all pictures, so more pictures do not cancel it. The answer knows the turn of each part to
a few degrees, and that is better than what one small patch shows. Also, some places are wrong by several pixels and
others by a tenth of a pixel, and the calculation must know which.

**In:** the present answer, and for each point and picture the place, the table $A$ and a small piece of the picture.
**Out:** new places, each with its own blur.

The program keeps a square of 39 × 39 pixels around each place that it found, because all pictures together would need
too much memory.

1. The program assumes that the surface around a point is one small flat piece that moves with its part. Only the tilt
   of this piece is unknown.
2. It calculates the tilt that explains the measured tables $A$ of all pictures of the point best. Tables that do not
   fit the others count less.
3. The tilt and the motion of the part give a new table $A$ for each picture. The answer also gives the place where the
   point should be.
4. The program [makes the place exact](#make-the-places-exact) once more. It begins at the expected place, in the full
   picture only, and keeps the new table $A$. So it changes only place, contrast and brightness.
5. It searches a second time with a smaller patch: the weight is $e^{-|o|^2/12}$. When the patch shows two things that
   move in different ways, for example the part and the wall behind it, the two searches end at different places.
6. The blur of the place comes from the two searches:

$$
b = 0.42\,\Big(1 + \frac{d}{0.2} + \frac{1 - q}{0.04}\Big),\qquad b \le 4.2
$$

- $b$: the blur. A place with a blur of 2 counts as two times less exact than a usual sharp place.
- $d$: the distance between the two places, in pixels.
- $q$: the likeness of the two patches, up to 1.

In words: a place counts much when the patch looks the same as at the start and both searches agree. On the last two
parts of six simulated arms, the usual error of the best places was 0.1 pixels, and of the worst ones 2.2 pixels.

Each new answer starts again from the places that the tracker found. A wrong early answer therefore leaves no trace. An
axis error of 5 degrees changes the stretch by only a few hundredths, so the answer does not pull the places to itself.
A test showed this: in 12 recordings, the axis of the last joint was first turned away by 10 degrees. After two rounds
the error of this axis was nearly the same as without the change: the largest difference was 0.6 degrees.

The program uses only an answer that is sure of the parts: it explains the pictures, it has one joint for each motor,
and no other machine explains the pictures as well. On a machine with closed loops or gears, the first answers can have
wrong parts, and these would pull the places to themselves. The places then stay as the tracker found them.

A wrong answer can look right after the first few pictures. So the program also compares each answer with the places
that the tracker found, not only with the corrected ones. It divides each distance by the blur of the place. When the
median of these values is more than twice the usual error of a point, all places go back to where the tracker found
them. Twice the usual error is 0.8 pixels in a picture up to 1280 pixels wide, and more in a wider one.

**When it fails.** A place is not found again when the likeness is 0.80 or less, when it is 5 pixels or more from the
expected place, or when the surface faces away from the camera. The place of the tracker then stays, with a blur of 4.
Rough places of plain points get the same blur. Without an answer, and for points of the simple tracker, nothing changes.

**Files:** `crates/vision/src/piece.rs`, `crates/vision/src/held_shape.rs`, `crates/estimator/src/patch_shapes.rs`,
`crates/estimator/src/expected_places.rs`, `crates/learner/src/firm_places.rs`

## The simple tracker

If the network's files are missing, the program follows points with an older method.

**Problem.** The program must also work when the files of the neural network are missing.

**In and out:** the same as above, but only clear points, and every place has the usual blur of 1.

For each new picture, the program does this:

1. It follows each point from the last picture to the new one, with the method of Lucas and Kanade in 4 picture sizes.
   The first guess is that the point goes on as it did in the last step. The second guess is that it stands still.
2. If both fail, it searches a wide area: up to 52 pixels to each side, in a picture of a quarter of the size. The best
   place must have a likeness of more than 0.7.
3. It follows the point back. The way back must end within 0.7 pixels of the start.
4. It compares the point with the *first* picture. The likeness must be more than 0.80, and this step may move the place
   by less than 3 pixels. Small errors therefore do not add up from picture to picture.
5. It drops points that no longer move with their neighbors.
6. It looks for lost points, up to 3 times. At least 4 neighbors must agree on a common shift, turn and size to within
   2.5 pixels. They then show where the lost point should be. Without such neighbors, the program looks where the point
   was last, and asks for a likeness of more than 0.93.

**Files:** `crates/vision/src/tracker.rs`, `crates/vision/src/search.rs`, `crates/vision/src/neighbors.rs`

## Remove the drift of the picture

The whole picture can shift a little by itself. This step takes that out, using spots in the background.

**Problem.** Automatic focus makes the whole picture a little larger or smaller, and a desk trembles. Points then seem
to move although the machine stands still.

**In:** the places of corners behind the machine, in the first picture and now. **Out:** one change of size, turn and
shift for the whole picture. The program then takes this change out of every point.

1. It finds the background corners again ([a moved camera](moved-camera.md) explains how).
2. The first guess is the median shift (half of the shifts are smaller).
3. It leaves out corners that miss the guess by more than 3 times the median miss plus 0.02 pixels, and calculates
   again, up to 6 times. Things that moved by themselves drop out.

**When it fails.** With fewer than 10 corners, the program changes nothing.

**Files:** `crates/vision/src/drift.rs`, `crates/learner/src/lane.rs`

## Choice of the tracker

The program uses the first tracker in this list that it can use. Each row is one tracker.

| Order | Tracker | When |
|---|---|---|
| 1 | A tracker plugin (an add-on) | You selected one, and there is one camera |
| 2 | The neural network | Its files are there |
| 3 | The simple tracker | Otherwise |

**File:** `crates/workbench/src/following.rs`

Next: [which motor moves which part](finding-the-structure.md).
