# How the tests measure errors

This says how the tests measure how wrong a learned machine is. In [simulation](simulator.md) (a pretend machine inside
the computer), the real structure is known, so the tests compare what the program learned with it. The program itself
never sees the real structure.

- A **joint** is a place where two parts move against each other. An **axis** is the line that a joint turns about, or
  the direction in which it slides.
- The **median error** is the middle one: half of the errors are smaller.

```mermaid
flowchart LR
  A[Learn] --> B[Learned machine]
  B --> C[New positions]
  D[Real machine] --> C
  C --> E[Angle error]
  C --> F[Tip error]
```

## Error of an axis

This measures how far each learned turning line points from the real one.

**In:** the learned and the real machine. **Out:** one angle in degrees for each motor.

The test turns both axes into the view of the camera at the start position. The error is the angle between them. A motor
without a learned joint counts as 90 degrees.

Each row is one possible outcome for a motor.

| The program says | The error is | The result counts as |
|---|---|---|
| Learned | up to 5 degrees | Right |
| Learned | more than 5 degrees | **Wrong** |
| Not learned | any | Not learned |

A wrong joint is worse than one that is not learned, because you would trust it. The tests therefore count the wrong
joints separately.

**Files:** `crates/learner/tests/common/mod.rs`, `crates/learner/examples/scene_trial/`

## Error of the tip

This measures how far off the end of the arm would be.

**Problem.** Small errors of several axes add up. The tip, the end of the last part, shows the sum.

**In:** the learned and the real machine. **Out:** the median and the largest distance, as a share of the arm's length
when it is stretched out.

1. The camera does not know the size, so the test takes one real length: the distance from the camera to the axis of the
   second joint.
2. It marks one spot: the place where the learned model has its tip at the start.
3. It moves the real and the learned arm to 20 random positions that the program never saw. Each joint turns by up to
   26 degrees (0.45 radians) to each side.
4. In each position, it measures the distance between the spot on the real arm and the spot on the learned arm.

An error of 1% on an arm of 700 millimeters is 7 millimeters.

**File:** `crates/learner/tests/common/mod.rs`

## Error of the followed points

This measures how far each followed point is from the spot that it started on, and how much that changes the axes.

**In:** the recording of one simulated run, and the simulated arm. **Out:** tables of the point errors in pixels, and the
axis errors with better points.

1. The test finds the spot on the true surface under each point in the first picture.
2. It moves the spot with the true joints and calculates where it must appear in each later picture. The followed place
   minus this place is the error.
3. It lists the errors by part, by the slant of the surface to the camera, by the distance to an edge, and by how far
   the part turned.
4. It calculates the arm again from the true places, with random errors of the same sizes. If the axes get much better,
   the errors are not random: the points slide.
5. It does the same with only some places replaced or left out. This shows which points cause the error.

**Files:** `crates/learner/examples/track_errors/`

## Points beside the machine

This counts how many of the selected points are not on the arm. It takes seconds, because nothing is learned.

**In:** the simulated arm, its background and the camera position. **Out:** the number of points beside the arm, and the
number on each part.

1. The arm swings each motor, as at the start of learning, and the program [selects its points](following-points.md#select-points).
2. The test follows the line of sight through each point. If the line misses the true arm, the point is beside it.

**File:** `crates/learner/examples/chosen_points/main.rs`

## Machines of any shape

Hands and rings of bars need a different comparison.

**Problem.** On a hand or in a closed loop, one tip is not enough, and the learned parts have no names. The test must
first find out which learned part belongs to which real one.

1. The test looks up on which real part each point was in the first picture. A learned part can belong to the real part
   that has most of its points, or to one with at least a quarter as many. Of these, the test takes the one that moves
   most like it.
2. It moves both machines to 20 random positions inside the range that the program visited.
3. It compares how each part moved: by the angle, and by the place as a share of the machine's size.
4. It uses one size for the whole machine. It also lets the whole learned machine stand up to 60% nearer or farther,
   because one camera shows the distance poorly.

A part is wrong when the program says that it is learned, and the angle is off by more than 5 degrees or the place by
more than 5% of the machine's size.

For a closed loop, the test also turns the motor through its range in 80 steps and compares the positions of the joints
without a motor.

**Files:** `crates/learner/examples/machine_trial/judge.rs`, `crates/learner/examples/machine_trial/identity.rs`,
`crates/learner/examples/machine_trial/passive.rs`

## Tests of single methods

A test of the whole program does not show which method failed, so some tests check one method each. Each row is one
method and how it is tested.

| Method | How it is tested | Passes when |
|---|---|---|
| [The calculation](calculation.md) | The test calculates the exact places of 24 points on each part and adds random errors. There are no pictures and no tracker | Different for each test |
| [Following points](following-points.md) | A simulated arm turns each motor by five steps. The real place of each point is known | At most 10% of the places wrong with the neural network, and at most 1 in 12 with the simple tracker |
| [Moved camera](moved-camera.md) | The camera is pushed in the simulation | The model fits the new picture to less than 1 pixel (median), and the camera position is within 10 millimeters |
| [Ends of the joints](joint-ends.md) | The real stops are known | Within 3 degrees of the stop, and never beyond it |
| [Planning](planning.md) | 500 random moves and 500 targets for the tip. A second contact test, written separately, checks each path | No contact. The tip is less than 4 millimeters from its target |
| [Correction with the camera](driving.md#correct-the-tip-with-the-camera) | The same targets with and without the correction | The mean error gets smaller |

**Files:** `crates/estimator/tests/`, `crates/learner/tests/`, `crates/motion/tests/`,
`crates/workbench/src/arm/correction_tests.rs`

## Test with a real recording

Recordings of real arms show whether the model predicts new pictures.

**Problem.** For real pictures of a machine, nobody knows the exact structure.

**In:** the recorded pictures and motor positions of a real arm. **Out:** an error in pixels.

1. The test divides the recording into blocks of 10 positions and hides every fifth block.
2. The program learns from the rest.
3. For the hidden blocks, it calculates where each point must appear, only from the motor positions.
4. The test compares this with the places where the points really are. It gives the error next to a simple guess: that
   nothing moves.

This shows whether the model predicts new pictures. It does not show the error of each axis.

**File:** `crates/learner/examples/recording_trial/`

## Results

The measured results are on separate pages. [Test results](../guide/results.md) gives the numbers. The [report of the main test](../trials/scene-trial-exam-2.md)
gives the plan and every run.

Back to the [overview](README.md).
