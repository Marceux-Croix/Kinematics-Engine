# Checks on each joint

The program tests its own result and marks every joint it is not sure of, so that you do not trust a wrong answer. The
[calculation](calculation.md) always gives a machine, also from bad pictures. A **joint** is a place where two parts
move against each other, like an elbow.

- **Learned** means that the joint passed all checks.
- **Not learned** means that a check failed. The program says "The program is not sure of joint N:" and gives the reason
  of the first check that failed.

A joint is never surer than the joints that carry it, which are the joints between it and the base. An error at the
shoulder also moves the elbow. Most checks therefore look at all these joints together.

A joint can pass and still be a few degrees off. The [tests](measuring-errors.md) measure how often that happens.

## The checks in order

The program runs these checks in order. A joint gets the message of the first one that fails.

**In:** the calculated machine, its uncertainty, and the other possible answers. **Out:** for each joint, nothing or one
reason.

Each row is one check: the question, its limit, which joints it marks and the message you see. "Whole machine" means
that the check marks every joint.

| No. | Check | Limit | Applies to | Message |
|---|---|---|---|---|
| 1 | Were there enough points to calculate the joint? | 4 points | the joint and the joints that carry it | "the camera cannot see this part well enough" |
| 2 | Is it clear whether the joint turns or slides? | [Slides](slides.md) gives the limits | the joint and the joints that carry it | "the motion is too small to tell whether this part turns or slides; let it move farther" |
| 3 | Did a motor that moves a chain of bars turn far enough? | 40 degrees (0.7 radians) | whole machine | "the motor turned too little to show how its parts are connected; let it move farther" |
| 4 | Is it clear which of two neighboring joints carries the other? | see [below](#is-there-a-second-answer) | both joints and all joints that they carry | "it is not clear which of two joints carries the other; let both motors move farther" |
| 5 | Is it clear whether a closed loop or gears move the part? | [Loops and gears](loops-and-gears.md) gives the limits | the joint and the joints that carry it | "a closed loop and gears explain this part equally well; let the motor move farther" |
| 6 | Does at least one joint turn? | 1 joint | whole machine | "every part only slides, so the pictures do not show the true directions" |
| 7 | Is every moving part explained? | see [below](#parts-that-the-program-does-not-understand) | whole machine | "one part moves in a way that the program does not understand yet" |
| 8 | Is the view angle of the first camera certain? | standard deviation of the focal length 15% | whole machine | "the pictures do not show the lens well enough; let more joints move, or move farther" |
| 9 | Is the view angle possible for a webcam? | focal length 0.5 to 1.6 picture widths (90 to 35 degrees), with about 10% to spare | whole machine | "the camera is too far away to tell near from far; move it closer" |
| 10 | Do the points and the parts of the data agree? | see [below](#do-parts-of-the-data-agree) | joint or whole machine | "the surface is too plain to follow; add a sticker or a few pen marks" |
| 11 | Is there no mirrored machine that fits as well? | see [below](#is-there-a-second-answer) | the joint | "two answers fit equally well; move the camera to the side" |
| 12 | Does the picture show enough of the part? | see [below](#does-the-picture-show-enough-of-the-part) | the joint and the joints that carry it | "this part is too small or too plain in the picture; move the camera closer, use larger pictures or add a sticker" |
| 13 | Do the pictures show how large the branch is? | see [below](#how-large-is-each-branch) | the whole branch | "one camera cannot tell how large and how far away this part is; add a second camera" |

Why the view angle has two checks: the pictures show the product of view angle and distance much better than each of
them alone. An error in the view angle tilts every axis. On a machine where one motor moves several parts, the axes are
parallel and show the lens poorly. Check 8 there also asks for a focal length of 0.6 to 1.3 picture widths (80 to 42
degrees).

**File:** `crates/estimator/src/model.rs` (`doubt`)

## How large is each branch?

A **branch** is everything that hangs on one joint of the base. An arm has one branch. A hand has one for each finger.

**Problem.** Suppose that only one camera sees a branch. If the branch were twice as large and twice as far away, every
picture would stay exactly the same. For an arm this does no harm: the size of a whole machine is free anyway, and one
length from a ruler sets it. But two fingers that only one camera sees do not show how they lie to each other. In one
run with a hand, the program used the answer of one camera alone. All 16 directions were right, all places were wrong, and
all joints counted as learned.

**In:** the finished machine and all points. **Out:** the joints of the loose branches.

1. A camera sees a branch when the answer uses at least 4 of its points there.
2. A branch that two cameras see is firm. When there is one, every branch that is not firm counts as not learned.
3. When there is none, the branch with the most points is the yardstick, and all others count as not learned.

Branches that form a closed ring count as one, because the ring ties their sizes. Branches on one motor count as one too:
the gears between them touch, so the parts lie side by side. The pictures of one camera do not prove this place. An arm
always passes this check.

**File:** `crates/estimator/src/loose_branches.rs`

## Do parts of the data agree?

If the answer changes much when the program uses only half of the data, it is not sure.

**Problem.** The calculated uncertainty assumes random errors. On a plain surface, many points slip in the same
direction. The result is then wrong, but looks certain.

**In:** the finished machine and all points. **Out:** for each joint, its **disagreement**: the largest change of its
axis, in radians.

1. The program makes four smaller sets of data:
   - only positions in which the motor with the largest turn turned forward;
   - only positions in which it turned backward;
   - only points on the right half of each part;
   - only points on the left half of each part.

   The halves are made for each camera on its own, so that every half has points from every camera. A camera that was
   moved counts as a second camera.
2. It calculates the machine again from each set.
3. It compares each axis with the axis from all data. The largest angle is the disagreement.

For a joint without a motor, differences of its position count too. For parts that gears turn, differences of the places
of their axes count too. If a joint moves fewer than 4 points, its disagreement counts as infinite. A joint without a
motor is not counted this way. The disagreement is also infinite when two cameras contradict each other about one arm of
a branched machine.

**A flat ring.** A closed ring of parts can move in one flat plane, with all axes parallel. A camera in front of the
plane hardly shows how the plane is tilted, but it shows well how the parts move against each other. The program
therefore looks at the tilt that all axes share on its own:

- The sets of data may differ in this tilt by up to 6 degrees (0.105 radians). The program gives the difference as the
  uncertainty of the directions.
- The program calculates the machine once more with a usual lens that is held still. This answer counts as one more set
  of data. When it agrees, the lens does not matter, and check 8 is left out. This holds for one camera only. Two
  cameras show the lens well, so an unusual lens then means an error.
- Two cameras contradict each other when more than half of all points of one camera are dropped.

Check 10 (do the points and the parts of the data agree) fails in these cases. Each row is one case and which joints it
marks.

| Case | Limit | Marks |
|---|---|---|
| The median distance between seen and calculated points is too large | 2 times the noise (0.8 pixels) | whole machine |
| More than half of the joints disagree | 3 degrees (0.0524 radians) each | whole machine |
| A joint on the base disagrees, and it moves more than a quarter of all points | 3 degrees | whole machine |
| The joint, or one that carries it, disagrees | 3 degrees | the joint |

**Why 3 degrees.** In 89 test runs in simulation, 507 joints were below this limit, and none was off by more than 4
degrees. The first joint that was off by more than 5 degrees had a disagreement of 4.2 degrees.

A disagreement above 2.1 degrees (70% of the limit) already makes the program look at the joint again
([next move](next-move.md)).

**Files:** `crates/estimator/src/agreement.rs`, `crates/estimator/src/flat_ring.rs`, `crates/estimator/src/split_view.rs`

## Does the picture show enough of the part?

A small error of a point turns the axis of a small part much more than that of a large one.

**Problem.** On a plain part, all points can slip together by about a pixel. All parts of the data then give the same
wrong axis, so the check above sees nothing.

**In:** the finished machine, the cameras and the followed points. **Out:** for each joint, whether the picture shows
too little of its part. There are three tests, and one of them is enough to refuse the joint.

**First test: the size of the part**

1. For each point that the joint carries, the program calculates its distance $r$ from the axis, in pixels of the
   camera.
2. It takes the median of these distances. With two cameras, the one that shows the part larger counts.
3. A slip of one pixel turns the axis by about $1/r$ radians. If this is more than the 3 degrees of the check above, the
   part is too small. The limit is therefore 19 pixels.

**Second test: how exact the points are**

Points on a plain surface have few marks to hold on to. When the joint turns far, all of them can drift the same way,
and by more than one pixel.

1. Each point has a [blur](following-points.md#correct-the-places-with-the-answer) $b$ in each picture. It is about 1 for a
   sharp place and up to 4.2 for a rough one. A place with a blur of 2.5 or less stays on its part and counts with no
   slip. A rougher place counts with a slip of $b$ pixels.
2. The slip grows with the turn of the joint, up to this size at the largest turn. The program tries four ways: to the
   side and down, each growing evenly with the turn or with its square.
3. For each way it calculates how far the axis turns when all points of the part slip together. This takes one step of
   the [calculation](calculation.md), because small errors change the answer in proportion.
4. If the largest of the four turns is more than 3 degrees, the picture shows too little of the part.

**Third test: points that drift together**

Points on a smooth part can also slide along it while their places look sharp. The axis then turns until it fits most of
this drift. The rest of the drift stays visible: whenever the joint is near one position, the points miss in the same
direction.

1. The program divides the way of the joint into 12 equal pieces.
2. For each piece it takes the differences between seen and calculated places of all points on the part. One step of the
   [calculation](calculation.md) tells how far these differences pull the axis. Random errors in a piece cancel, and a
   common drift does not.
3. It adds the squares of the 12 pulls and takes the root.
4. The axis took up more of the drift than the rest shows, so this turn counts 5 times. If the result is more than 3
   degrees, the picture shows too little of the part.

More moves do not make a part larger or its surface richer, so the program does not look at the joint again for this reason
alone. All tests leave out joints that slide, and joints whose axes a closed loop or gears hold.

**Why the first test exists.** In one run of the [fourth final test](../trials/scene-trial-exam-4.md), a joint counted as
learned but was off by 5.94 degrees. The arm was far away in a picture 1280 pixels wide, and the points of the part were
17.5 pixels from the axis. In 60 other recordings, 347 joints counted as learned. The smallest distance among them was 23.8 pixels,
and the largest error 2.69 degrees.

**Why the second test exists.** In a later run with two webcams, the last joint of a small arm counted as learned but was
off by 8.35 degrees. Its points were on a plain place and drifted together by 2 to 6 pixels, so all parts of the data
gave the same wrong axis: they differed by only 1.3 degrees. The part was large enough for the first test. The second
test gives 3.07 degrees and refuses the joint.

**How far to trust the second test.** This is the only wrong joint of its kind so far, and it is just above the limit. In
168 recordings, 907 joints passed the check of agreement and the first test. The second test refuses at most three of
them: the wrong joint, and two that were right within 0.8 degrees. A first version also counted places with less blur. In
the [fifth final test](../trials/scene-trial-exam-5.md) it refused 6 joints that were right within 1.9 degrees, so it was
replaced after that test.

**Why the third test exists.** In a run of an industrial arm on a rail with two webcams, the fifth joint of the arm counted
as learned but was off by 8.5 degrees. Its points slid along the part by about 1 pixel, and at times by more than 5. With
exact places for the points on this part, the same calculation was off by 0.5 degrees. Most of the places looked sharp,
so the second test told only 0.3 degrees, and the parts of the data differed by 1.9 degrees. The third test gives 4.1
degrees and refuses the joint.

**How far to trust the third test.** The factor of 5 comes from few cases: three joints that were off by 5.3 to 9.4
degrees, for which the test gives 4.1 to 5.8 degrees. Two of them were already refused by another check. The other 116
joints that counted as learned in the same 21 recordings were right within 3.3 degrees, and the test gives at most 2.0
degrees for them.

**Files:** `crates/estimator/src/picture_size.rs`, `crates/estimator/src/common_slip.rs`,
`crates/estimator/src/shared_drift.rs`

## Is there a second answer?

Sometimes two different machines explain the pictures equally well. There are two such cases.

### A mirrored machine

**Problem.** From far away, a machine and its mirror image in depth look almost the same.

**In:** the best machine and the mirrored ones from the [calculation](calculation.md#look-for-a-better-answer). **Out:**
a second answer for a joint, if there is one.

A second answer counts when both are true:

- Its error is larger by less than 12 squared standard deviations of the point error. Chance alone gives a larger
  difference only about once in 2000 cases.
- Its axis differs by more than 3 degrees (0.05 radians). Otherwise it does not matter which answer is right.

A camera that looks from the side, or a second camera, separates the two answers.

**File:** `crates/estimator/src/mirror.rs`

### Two joints in the other order

**Problem.** Few points can lie on the part between two joints. The pictures then hardly show which joint carries the
other.

**In:** the best machine, and the same machine with two neighboring joints in the other order, from the
[calculation](calculation.md#two-joints-in-the-wrong-order). **Out:** a second answer for both joints and for all joints
that they carry, if there is one.

The other order counts as a second answer when its error is not clearly larger. Clearly larger means both:

- by more than 12 squared standard deviations of the point error;
- by more than 1% of the whole error, because the errors of real pictures are not all random.

A joint in the wrong order would move the wrong parts, so the size of the difference between the axes does not matter
here. Positions in which both motors have turned far separate the two answers, and the program looks for such
[positions](next-move.md) itself.

The price is small. In 25 recordings of arms and two of a hand, 169 joints counted as learned, and this check refused none
of them. The error of every other order was larger by at least 3%. The check marked joints in two more recordings, in
which no joint was learned before either.

**File:** `crates/estimator/src/settle_order.rs`

### Two joints that do not explain the poses in which both moved

**Problem.** Two joints in the wrong order explain every pose in which only one of them moved. Only the few poses in which
both moved show the fault, and among all poses these look like chance errors. The comparison above can miss it, because
both orders can be wrong when something else is wrong too, such as the lens.

**In:** the finished machine and all points. **Out:** pairs of neighboring joints that are not explained.

1. For each joint and the joint that carries it, the program takes the poses in which both stand at least 0.15 radians
   (9 degrees) from the reference pose.
2. It takes the distance between the seen and the calculated points on all parts beyond the joint, in these poses only.
3. When the median distance is more than 2.7 times the usual point error, check 4 marks both joints and all joints that
   they carry. Fewer than 20 sightings say nothing.

**Why 2.7.** In recordings of the simulated hand, right answers had at most 2.1 times the point error, and answers with
joints in the wrong order at least 3.3 times. In 50 recordings of three arms with one or two webcams, the largest value was
2.1 times. So the check refuses no right answer there.

**File:** `crates/estimator/src/both_moved.rs`

## Parts that the program does not understand

Some motions fit none of the kinds of joint that the program knows.

**Problem.** The program knows turns, slides, gears and closed loops of bars. A machine can have something else, for
example a cam.

Check 7 (is every moving part explained) fails when one of these is true:

- A motor that moves several parts leaves more than a third of its points unexplained, or a tenth of them or more
  moves together in its own way.
- A part of such a machine turns differently from the calculation. The difference must be more than 1.5 degrees, and
  more than 4 times what the errors of its points can explain. A part that no camera shows well enough also counts.
- A joint with a free gear ratio turns very little (less than 7 degrees, or 0.12 radians), and its points miss by more than
  1.4 times the noise, or two groups of them go in opposite directions. This is a sign that no simple gear moves it.

**Files:** `crates/estimator/src/linkage_check.rs`, `crates/estimator/src/linkage_parts.rs`,
`crates/estimator/src/own_motion.rs`, `crates/estimator/src/coupled.rs`

## Other messages

These messages come from other steps. Each row is one message and its cause.

| Message | Cause |
|---|---|
| "this motor did not move, so nothing is known about it" | See [motors to joints](finding-the-structure.md#motors-to-joints) |
| "the camera sees nothing move with this motor" | As above |
| "the camera sees too little move with this motor" | As above |
| "this motor always moved together with another one, so the part of each is not known" | As above |
| "some points that this motor moves do not follow its joint" | A part of the points does not fit the joint |
| "this camera sees too little of the machine" | The camera has fewer than 8 usable points |
| "the limits are not measured yet" | The [ends of the joints](joint-ends.md) are still to be found |

## What to do

You can often help. Each row is one kind of reason and what helps.

| Reason | What helps |
|---|---|
| Too plain, or the part is not seen well | Stickers or pen marks on the part, more light, or a second camera |
| Two answers, or the lens is not clear | Move the camera closer or to the side, or add a second camera |
| The motion is too small, or the order of two joints is not clear | Make room around the machine, so that it can turn farther |

Next: [the next move](next-move.md).
