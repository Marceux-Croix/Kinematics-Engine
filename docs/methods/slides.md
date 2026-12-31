# Joints that slide

This method is meant to find out whether a joint turns or slides. A **joint** is a place where two parts move against
each other: an elbow turns, a drawer slides. In simulation, the program learned [a rail that carries a
whole arm](../evidence/m4-arm-on-a-rail.md), but not [small sliding parts](../evidence/m4-sliding-parts.md).

This is hard because a turn about a far axis looks almost like a slide. A door that is 10 meters wide moves its handle
almost in a straight line.

```mermaid
flowchart LR
  A[Straight paths] -->|yes| B[Calculate as slide]
  A -->|no| E[Turns]
  B --> C[Calculate as turn]
  C --> D[Compare]
```

## Are the paths straight?

This is a quick first test: only joints whose points move in straight lines can be slides.

**Problem.** It takes long to calculate every joint in both ways. A fast test first finds the joints that can be slides.

**In:** the paths of the points while one motor moves alone. **Out:** yes or no for each joint.

When a part slides, all its points go in the same direction in space. In the picture, their paths are then straight
lines that are parallel or that meet in one place, like rails that meet at the horizon. The formula says where a point of a sliding part appears after the motor has moved. The program uses it to test
whether all paths fit one slide:

$$
x(q) = \frac{x_0 + q\,k\,a}{1 + q\,k\,b}
$$

- $x(q)$: the place of the point after the motor moved by $q$. $x_0$: its place at the start. Both are measured from the
  middle of the picture.
- $a$ (two numbers) and $b$ (one number): the direction of the slide. They are the same for all points of the part.
- $k$: one number for each point. It is large for a point close to the camera.

In words: all points go toward the same place, and near points go faster. If $b$ is zero, the part slides across the
view, and all paths are parallel.

The program calculates $a$, $b$ and $k$, and measures how far the points are from these lines. The joint can be a slide
when the median distance is below 3 times the noise (1.2 pixels) or below 3% of the length of the path, whichever is
more. Every camera with at least 4 points on the part must say so. The test needs no view angle and no distance.

**File:** `crates/estimator/src/straight.rs`

## Slide or turn?

For joints with straight paths, the program tries both explanations and compares them.

**Problem.** A short path of a turning joint also looks straight.

**In:** a joint with straight paths, and the calculated machine. **Out:** slide, turn, or not clear.

1. The program [calculates](calculation.md) the machine with this joint as a slide, and with it as a turn.
2. It calculates a third machine, in which the joint turns about an axis at 5 times the size of the machine. It tries 8
   directions for this axis.
3. It compares the errors. "Clearly" means by more than 12 squared standard deviations of the point error, and by more
   than 0.5% of the whole error.

Each row is one outcome of the comparison and what the program decides.

| Result | Decision |
|---|---|
| The turn is clearly better than the slide | The joint turns |
| The slide is clearly better than the turn about the far axis | The joint slides |
| Neither | Not clear |

**When it fails.** If the result is not clear, the program keeps the slide, because it is simpler, and marks the joint
as not learned: "the motion is too small to tell whether this part turns or slides; let it move farther".

**File:** `crates/estimator/src/kinds.rs`

## A machine that only slides

If every joint slides, the pictures cannot show the true directions. A machine with slides only, such as a gantry (a
frame with a carriage that runs along rails), looks the same through many lenses, each with other angles between the
rails. A joint that turns shows the lens, because the program knows the angle from the motor.

Without any turning joint, every joint is marked as not learned: "every part only slides, so the pictures do not show
the true directions".

**File:** `crates/estimator/src/model.rs`

Next: [a moved camera](moved-camera.md).
