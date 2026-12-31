# The calculation

This is the main calculation: from the pictures and the motor positions, the program finds where each axis is in space
and where each camera stands. An **axis** is the line that a joint turns about, like the pin of a door hinge. A **joint**
is a place where two parts move against each other. A **point** is a small spot on the machine that the program follows
in the pictures.

The method is called bundle adjustment. The program guesses a machine, calculates where its points must appear in the
pictures, compares this with the real pictures, and improves the guess.

```mermaid
flowchart LR
  A[Start values] --> B[Predict pictures]
  B --> C[Compare]
  C --> D[Improve]
  D --> B
  C --> E[Other answers]
  E --> F[Uncertainty]
```

A picture cannot show everything. It has three limits:

- **One camera cannot see size.** A small machine close to the camera gives the same pictures as a large machine far
  away. The program therefore calculates without a unit. You give a length later ([size](size-and-model-file.md)).
- **View angle and distance look alike.** A wide lens close by and a narrow lens far away give similar pictures. The
  difference shows only when points come clearly nearer or go farther away.
- **Near and far can change places.** From far away, a machine and its mirror image in depth give almost the same
  pictures.

## The unknowns

These are the numbers that the program has to find. Each row is one thing in the model, how many numbers it needs, and
what they are.

| For each | Count | What |
|---|---|---|
| Camera | 9 | 1 for the focal length (how narrow the view is), 2 for the bend of the lens, 3 for its direction, 3 for its place |
| Joint | 5 | 2 for the direction of the axis, 2 for its place, 1 for the gear ratio |
| Point | 3 | its place in space at the start position |
| Pin that closes a loop | 4 | see [loops and gears](loops-and-gears.md) |

Everything is measured from the first camera, so its own place and direction are fixed. The middle of the lens is
assumed to be the middle of the picture. The gear ratio is how far the joint moves when its motor moves by one unit. For
a turning joint it stays at 1 unless the program looks for gears. For a sliding joint it is always calculated.

**Files:** `crates/estimator/src/model.rs`, `crates/estimator/src/solver.rs`

## Predict the pictures

**Problem.** To compare a guess with a picture, the program must know where a point would appear.

**In:** a guess for all unknowns, and the motor positions. **Out:** the place of each point in each picture.

The first formula moves a point with its joints and gives its place as the camera sees it, so that the program can
compare a guess with a picture:

$$
X = C \cdot M_1(q_1) \cdots M_n(q_n)\cdot P
$$

$$
u = c + f\,\big(1 + k_1 r^2 + k_2 r^4\big)\begin{pmatrix} X_x/X_z\\ X_y/X_z\end{pmatrix},\qquad r^2 = \frac{X_x^2+X_y^2}{X_z^2}
$$

- $P$: the place of the point at the start position.
- $M_j(q_j)$: the motion of joint $j$ when the joint has moved by $q_j$ since the start. $q_j$ is the gear ratio times
  the movement of its motor. A joint without a motor gets $q_j$ from its [closed loop](loops-and-gears.md). The joints
  go in order from the base to the part of the point.
- $C$: the change from the first camera to the camera that took the picture.
- $X$: the place of the point as seen from this camera. $X_x$ is sideways, $X_y$ is down, $X_z$ is the distance.
- $f$: the focal length in pixels. $c$: the middle of the picture.
- $k_1$, $k_2$: the bend of the lens. With 0, straight lines stay straight. $r$: how far the point is from the middle of
  the view.
- $u$: the place in the picture, in pixels.

The second formula turns that place into pixels (dots of the picture).

In words: turn the point with its joints, divide by the distance, and enlarge by the focal length. A point at twice the
distance appears half as far from the middle.

**Files:** `crates/estimator/src/model.rs`, `crates/estimator/src/screw.rs`, `crates/mechanism/src/camera.rs`

## What is made as small as possible

**Problem.** No guess fits every point exactly. The program needs one number that says how bad a guess is.

This formula gives one number for how badly a guess fits. The program searches for the guess with the smallest one.

$$
E = \sum_i \rho\!\left(\frac{|u_i - \hat u_i|}{b_i}\right) + \text{extra terms}
$$

- $u_i$: a calculated place. $\hat u_i$: the place seen in the picture. The sum goes over all points in all pictures.
- $b_i$: the blur of the point. It is 1 for an exact place and 2.5 for a rough one. As soon as
  there is an answer, each place gets [its own blur](following-points.md#correct-the-places-with-the-answer), from 0.42
  to 4.2.
- $\rho$: a function that limits the effect of bad points. See the next section.

In words: add up the squared distances between the seen and the calculated places, and do not let a few bad ones decide.

The extra terms keep the guess possible. Each row is one of them, with what it does and why.

| Extra term | What it does | Reason |
|---|---|---|
| Lens bend | Pulls $k_1$ weakly to 0, and strongly outside −0.1 to 0.1. Holds $k_2$ at almost 0 | A free lens bend hides errors of the axes ([trial](../trials/lens-hold.md)) |
| Focal length | Pulls strongly when it is outside 0.5 to 1.6 picture widths. This is a view angle of 90 to 35 degrees | Normal webcams lie inside |
| Focal length, several parts on one motor | Also pulls weakly to 0.95 picture widths (55 degrees) | Such a machine shows little about the lens |
| Gear ratio | Pulls weakly to 1 | Most motors turn their joint directly |
| Loop | Pulls the two halves of a pin together. A gap of 0.1% of the distance costs as much as 3 pixels | A closed loop must stay closed |
| Parallel axes | Holds axes parallel where gears on one motor turn several parts. 1 degree costs as much as 30 pixels | Such parts turn about parallel axes |
| Facts from outside the pictures | Pulls the machine toward measured lengths, contacts of the tip and relations between axes, when there are any. [The page about them](outside-evidence.md) gives the weights | They say what the pictures do not show |
| Point behind the camera | Costs 10,000 for each sighting | It cannot be seen there |

**Files:** `crates/estimator/src/residuals.rs`, `crates/estimator/src/solver.rs`

## Protection against bad points

**Problem.** Some points slip to a wrong place. With plain squares, one point that is 50 pixels off counts as much as
2500 points that are one pixel off.

The program uses squares only up to a limit $c$. Beyond it, the error counts less. These two formulas, called Huber
and Cauchy, say how much an error counts:

$$
\rho_1(e)=\begin{cases}e^2 & e\le c\\ c\,(2e-c) & e>c\end{cases}
\qquad\qquad
\rho_2(e)=c^2\ln\!\left(1+(e/c)^2\right)
$$

- $e$: the distance between the seen and the calculated place, in pixels.
- $c$: the limit.
- $\rho_1$ (Huber) grows in a straight line beyond $c$. $\rho_2$ (Cauchy) grows still more slowly, so far points hardly
  count. Only the fine calculation uses $\rho_2$. It starts from a guess that is already nearly right.

In words: a small error counts by its square, and a large one counts much less than its square.

Each row is one stage of the calculation and the limit it uses.

| Stage | $c$ | Reason |
|---|---|---|
| Rough | 3.2 pixels | The guess is still bad, so good points are also far off |
| Normal | 1.6 pixels | 4 times the usual point error of 0.4 pixels |
| Fine | 0.8 pixels | The guess is good, so far points are bad points |

The program also removes points:

- Between two calculations, a point may move to a neighboring part if this lowers its error by more than 2%.
- A point is dropped when its median error is more than 3 times the median of all points. This limit is never less than
  1.2 pixels.
- For closed loops and gears, a point is also dropped when its distance from the middle of all points is more than 8
  times the median distance.
- After the fine calculation, dropped points that now fit come back, up to 3 times, as long as this helps by at least
  1%.

**Files:** `crates/estimator/src/residuals.rs`, `crates/estimator/src/reassign.rs`,
`crates/estimator/src/wild_points.rs`

## How the guess improves

**Problem.** The error $E$ depends on hundreds of unknowns at once.

The program improves its guess step by step with the method of Levenberg and Marquardt. In each step it solves this
equation to find how to change the guess:

$$
(H + \lambda D)\,\Delta = -g
$$

- $g$: how the error changes when each unknown changes a little.
- $H$: how these changes themselves change, estimated from the first derivatives. $D$: the diagonal of $H$.
- $\Delta$: the step, one number for each unknown.
- $\lambda$: the caution. A large $\lambda$ gives a short, safe step. A small $\lambda$ gives a long step straight to
  the expected lowest error.

In words: find the change of the guess that should lower the error most, and keep it short while the program is unsure.

1. $\lambda$ starts at 0.001.
2. If the step lowers the error, the program keeps it and multiplies $\lambda$ by 0.2.
3. If not, it takes the step back, multiplies $\lambda$ by 6, and tries again, up to 8 times.
4. It stops when a step improves the error by less than one part in a billion (one part in 10,000 while it compares
   loops and gears), or at a step limit between 8 and 60.

A point depends only on its own three unknowns and on the machine. The program therefore first removes the points from
the equation (Schur complement), and then solves the small rest for the cameras and joints. This saves most of the time.

**File:** `crates/estimator/src/solver.rs`

## Start values

**Problem.** The method only goes downhill. From a bad start it ends at a wrong machine.

**In:** the order of the parts and the points. **Out:** a first machine.

The program does steps 1 to 6 for each camera alone.

1. It tries four focal lengths side by side: 0.42, 0.75, 1.2 and 2.0 picture widths (view angles of 100, 67, 45
   and 28 degrees).
2. It adds one joint at a time, from the base outward, and uses the pictures in which only this motor moved. A joint
   needs at least 4 points. Points that have no place yet start at distance 1.
3. For each joint it tries 26 directions of the axis, spread over all sides, with 8 quick steps and at most 16 points
   each. It finishes the best 4 with all points and keeps the best one.
4. It holds the lens fixed while it adds joints. Then it frees everything.
5. It [corrects the order of the parts](finding-the-structure.md#correct-the-order), gives joints that were left out
   another try, and calculates again.
6. It keeps the best of the four answers. On a branched machine, another answer can explain one arm with an error that
   is at least 20% lower. The program then takes that arm from there, if the whole error gets lower.

Then it [joins the cameras](#several-cameras). It corrects the order of the parts, calculates again and moves points to
neighboring parts, up to 3 times. The fine calculation follows.

With more than one camera, a camera can get an unusual focal length (outside 0.6 to 1.3 picture widths). The program
then searches a second time from a lens of 0.95 picture widths, and keeps the answer with the lower error.

**When it fails.** With no moving points: "no point moved with any motor". When every start ends badly: "the pictures do
not lead to an answer".

**Files:** `crates/estimator/src/init.rs`, `crates/estimator/src/axis_start.rs`, `crates/estimator/src/best_branches.rs`

## Look for a better answer

**Problem.** The calculation can end at a mirrored machine, with a wrong view angle, or with two joints in the wrong
order.

The program starts again from changed answers and keeps the one with the lowest error. Each row is one new start and the
mistake it guards against.

| New start | Against |
|---|---|
| With one camera: a usual lens (0.95 picture widths) at the distance that fits, as it is and mirrored | A wrong mix of view angle and distance |
| For each joint: this joint and all that it carries, with near and far changed | A mirrored part |
| For each joint: this joint and the one that carries it, in the other order | [Two joints in the wrong order](#two-joints-in-the-wrong-order) |
| In these new starts: points behind the camera are put back in front | Points that went through the camera |
| Each joint with straight paths, as a slide and as a turn | A wrong kind of joint ([slides](slides.md)) |

If a mirrored machine, or one with another order, explains the pictures almost as well, the program keeps it as a
rival. The [checks](checks.md#is-there-a-second-answer) then mark the joint as not learned.

**Files:** `crates/estimator/src/far_view.rs`, `crates/estimator/src/mirror.rs`, `crates/estimator/src/front.rs`,
`crates/estimator/src/kinds.rs`, `crates/estimator/src/settle_order.rs`

### Two joints in the wrong order

**Problem.** The quick [correction of the order](finding-the-structure.md#correct-the-order) compares orders without
calculating the axes again. When two cameras were joined badly, all axes are still wrong at that moment, and a wrong
order can win. The calculation then fits the axes to the wrong order. After that, every other order looks worse, so the
quick correction does not come back.

**In:** a finished machine. **Out:** the machine with the best order, and the other orders that explain the pictures
almost as well.

1. For each joint that another joint carries, the two change places. All parts beyond both stay beyond both.
2. The program calculates the changed machine again, and points may move to neighboring parts. On a branched machine it
   uses only the arm with these two joints, which is faster.
3. A quick look uses every third position. An order that is worse there by more than 5 clear wins is left out. A clear
   win is the larger one of 1% of the error and 12 squared standard deviations of the point error.
4. For the other orders the program uses all positions. It starts twice, from the changed machine and from the answer
   of the quick look, and keeps the answer with the smaller error. It takes the best clear winner of each arm,
   calculates the whole machine again and starts again at step 1, until no order wins.

Two joints that a closed loop or gears tie together keep their order.

**Why this step exists.** In a run with a hand of 16 joints and two webcams, three of four fingers got their second and
third joints in the wrong order, and most of these joints counted as learned. The error of that answer was 2.3 times as
large as the error with the right order, but the quick correction could not find it.

**Why it starts twice.** The axes of the changed machine still belong to the other order, so the calculation can run
away from them. In a run of an industrial arm with one webcam near the table, the first two joints were in the wrong
order. The quick look did not rule out the right order. The calculation with all positions then ran away to a useless
lens, so the wrong order stayed, and the second joint counted as learned but was off by 16.2 degrees. With the second
start, the right order wins and this joint is off by 0.6 degrees.

**File:** `crates/estimator/src/settle_order.rs`

## Several cameras

**Problem.** Two cameras see different points, so there are no common points to match.

**In:** the points of each camera. **Out:** one machine, and the place of each camera.

1. The program calculates the machine from each camera alone. Both answers describe the same joints.
2. It turns, moves and resizes the second answer until its axes lie on the axes of the first. This needs at least 2
   common joints.
3. On a branched machine it can give each arm its own size in this step, because one camera shows little about the size
   of one arm compared with the next.
4. It calculates once more with all cameras together.
5. The program tests whether the camera that leads, the one with the most sightings, leads to the right answer. It uses
   the first solution of step 4, before the slow search for the kinds and the order of the joints:
   - A first solution is good when its error for each sighting is at most 1.6 times the square of the usual point error.
     If the first solution of the usual leader is good, that camera leads.
   - If it is not good, each other camera leads once too. Of the good first solutions, the one with the lowest error
     counts.
   - If none is good, all of them are finished, and the lowest error of the finished answers decides. A first solution with
     a lens that no usual webcam has is left out when there is another one.
   - If the usual leader is good but a joint stays in [doubt](checks.md) at the end, another camera takes over only when
     its answer has a lower error.
6. If a joint is still in [doubt](checks.md), the program also takes the machine that each camera shows alone. When one of
   them has more known joints, that machine counts, and the points of the other cameras are left out.

**Why step 5.** The camera with the most sightings can still see some parts badly. Its lens and its axes can then be so
wrong that no small step leads from them to the right answer.

**The lens of the first solution.** The parts of a hand are small, so one webcam alone hardly shows its lens. When a first
solution has a lens that no usual webcam has (focal length outside 0.6 to 1.3 picture widths), the program calculates a second one from a usual
lens. The second one counts, unless the first explains the pictures well. In a run of the
[third hand test](../trials/hand-test-3.md), both webcams began with a lens at the edge of what is possible. The start from a usual lens had a larger error at
first, 5.2 instead of 4.1 times the square of the point error, and an earlier version dropped it for this reason. Finished,
it had the smallest error of all (1.0), the right order of all joints, and a lens that is right within 5%.

**Why 1.6, and why finish all when none is good.** In the recordings of the hand tests, right first solutions had 1.05 to
1.25 times the square of the point error, and wrong ones 1.75 to 4.5 times. Two wrong first solutions tell nothing about
which one can still be repaired. An earlier version chose the lower one at once, and in one recording this gave a hand
with wrong joints. Finishing both takes longer, but only when the first look has failed.

**Why step 6.** A camera that sees the machine badly can learn wrong axes alone. Step 2 then lays the two answers on each other in a
wrong way, and the result can be worse than with one camera.
In two runs of the [fourth final test](../trials/scene-trial-exam-4.md), one camera learned the whole arm, and two cameras learned
nothing. The program then repeated seven runs with step 6, among them four that had learned nothing, also from the
[third test](../trials/scene-trial-exam-3.md). All four learned all six joints, one other run still missed a joint, and no joint was wrong. A person would
have waited 18 to 102 minutes.

The places of the webcams that are left out are not calculated. The program then draws no arm over their pictures, takes no
clicks in them and does not use them to correct the tip.

To save time, step 6 leaves out a camera that would need sliding joints or gears to explain its pictures.

**When it fails.** A camera that sees too little of the machine cannot help, but the others still can. A camera with
fewer than 8 usable points gets the note "this camera sees too little of the machine".

**Files:** `crates/estimator/src/cameras.rs`, `crates/estimator/src/best_leader.rs`, `crates/estimator/src/align.rs`, `crates/estimator/src/join_branches.rs`,
`crates/estimator/src/lend_branch.rs`, `crates/estimator/src/one_view.rs`

## How large is the error of the result?

**Problem.** The best guess can still be far off when the pictures say little about it.

**In:** the last $H$ (from the step above) and the errors of the points. **Out:** a standard deviation for each unknown,
which is the usual size of its error.

The formula says how far off each number can be.

$$
\Sigma = \sigma^2 H^{-1},\qquad \sigma = \frac{\mathrm{median}|u_i-\hat u_i|}{1.177}
$$

- $\sigma$: the standard deviation of the point error in pixels. The number 1.177 turns the median distance of a
  two-dimensional normal error into a standard deviation.
- $H$: the same as above, after the points are removed. It is large for an unknown that changes the pictures a lot.
- $\Sigma$: the table of uncertainties. The square root of an entry on its diagonal is the standard deviation of that
  unknown.

In words: an unknown is uncertain when the points are noisy, or when a change of the unknown hardly changes the
pictures.

When the program compares two answers, it gives their difference in units of $\sigma^2$. A difference of 12 happens by
chance about once in 2000 cases, so 12 is the usual limit.

This estimate assumes that all errors are random. Points that slip all in one direction break this rule. The program
therefore also calculates the machine from parts of the data and compares the results
([checks](checks.md#do-parts-of-the-data-agree)).

**Files:** `crates/estimator/src/solver.rs`, `crates/estimator/src/answer.rs`

Next: [the checks](checks.md).
