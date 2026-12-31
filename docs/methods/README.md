# Methods

These pages explain how the program learns how a machine is built and then moves it, one method per page. It turns the
motors, watches with a webcam, and calculates a **model**: a description of the parts and of how they move. The program
has run only on simulated machines. Arms work, four-bar linkages (a closed ring of four bars) often fail, a hand worked in
all 10 runs of its last test, and small sliding parts do not work.

## The order of the steps

The program first learns the machine and then drives it. The chart shows the steps in order: it moves, looks,
calculates and checks, and repeats until no joint is in doubt.

```mermaid
flowchart TD
  A[Move and take pictures] --> B[Follow points]
  B --> C[Which motor moves what]
  C --> D[Calculate the machine]
  D --> E[Check each joint]
  E -->|in doubt| F[Choose the next move]
  F --> A
  E -->|done| G[Find the ends]
  G --> H[Set the size]
  H --> I[Plan and drive]
```

The safety process runs all the time, between the program and the motors.

## All methods

Each row below is one method: what it does for you, the page that explains it, and the code files for programmers.

### Learn the machine

| Method | What it is for | Page | Main files |
|---|---|---|---|
| Follow points | Finds the same spots on the machine in every picture | [Following points](following-points.md) | `crates/vision`, `crates/neural` |
| Find the structure | Finds which motor moves which part, and the order of the parts | [Which motor moves which part](finding-the-structure.md) | `crates/estimator/src/drives.rs`, `structure.rs`, `order.rs` |
| Calculation | Finds every axis, every point and the camera in space, and how uncertain they are | [The calculation](calculation.md) | `crates/estimator/src/solver.rs`, `init.rs` |
| Checks | Decide whether a joint counts as learned | [Checks on each joint](checks.md) | `crates/estimator/src/model.rs`, `agreement.rs` |
| Outside facts | Use measured lengths, contacts of the tip and relations between axes as extra evidence | [Facts from outside the pictures](outside-evidence.md) | `crates/estimator/src/assisted.rs`, `facts.rs` |
| Gentle contacts | Touches the table with the tip and feels it with the motors, as extra evidence | [Gentle contacts with a table](touches.md) | `crates/touch` |
| Next move | Selects the moves that teach the most | [Choosing the next move](next-move.md) | `crates/learner/src/routine.rs`, `crates/estimator/src/next_pose.rs` |
| Gears and loops | Explain motors that move several parts | [Gears, second parts and closed loops](loops-and-gears.md) | `crates/estimator/src/gears.rs`, `coupled.rs`, `linkage.rs` |
| Slides | Find out whether a joint turns or slides | [Joints that slide](slides.md) | `crates/estimator/src/straight.rs`, `kinds.rs` |
| Moved camera | Notices a pushed camera and finds its new place | [A moved camera](moved-camera.md) | `crates/vision/src/steady.rs`, `crates/estimator/src/relocate.rs` |
| Lost steps | Notices in the pictures that a motor without a sensor lost steps, and corrects its count. Checks the start position after power-on | [Motors that count their steps](lost-steps.md) | `crates/learner/src/homing.rs`, `step_check.rs`, `start_look.rs` |
| Joint ends | Feels how far each joint can go | [The ends of the joints](joint-ends.md) | `crates/learner/src/probe.rs`, `crates/workbench/src/limits.rs` |
| Size and files | Sets the size from one length, and writes the model | [Size and the model file](size-and-model-file.md) | `crates/mechanism` |
| Part weights | Finds how the weight is spread over the parts, from what the motors report | [The weight of each segment](part-weights.md) | `crates/weights` |
| Body shapes | Finds the solid shape of each part from the outlines in the pictures | [The solid shape of each part](body-shapes.md) | `crates/body` |

### Use the machine

| Method | What it is for | Page | Main files |
|---|---|---|---|
| Planning | Finds a way to a target without contact | [Planning a move](planning.md) | `crates/motion` |
| Driving | Sends goals 50 times each second, and corrects the tip with the camera | [Driving](driving.md) | `crates/control`, `crates/workbench/src/arm.rs` |
| Routines | Play saved steps and moves that you showed by hand | [Routines and teaching](routines.md) | `crates/sequence` |
| Safety process | Keeps every motor inside its limits, and stops the machine | [The safety process](safety-process.md) | `crates/safety` |

### Test the program

| Method | What it is for | Page | Main files |
|---|---|---|---|
| Simulator | Replaces the machine and the webcams | [The simulator](simulator.md) | `crates/sim` |
| Error measures | Compare the learned machine with the real one | [How the tests measure errors](measuring-errors.md) | `crates/learner/tests`, `crates/learner/examples` |

The program can also take pictures from [real webcams](../guide/machines-and-cameras.md#real-webcams), but this was not tested with
a real one yet.

## Words

These words appear on several pages. Each row explains one.

| Word | Meaning |
|---|---|
| Axis | The line that a joint turns about, or the direction in which it slides |
| Capsule | A bar with round ends. The program uses it as the simple shape of a part |
| Disagreement | How far an axis changes when the program calculates it from only a part of the data |
| Joint | A place where two parts move against each other |
| Learned | The joint passed all checks |
| Link | A rigid part between joints |
| Median | The middle value: half of the values are smaller |
| Noise | The usual error of a followed point. The program uses 0.4 pixels (a pixel is one dot of the picture) for pictures up to 1280 pixels wide, and 0.6 at 1920 |
| Point | A small spot on the machine that the program follows in the pictures |
| Radian | A unit for angles that the code uses. 1 radian is 57.3 degrees. The command line shows degrees |
| Standard deviation | The usual size of a random error |
| Start position | The position of the machine in the first picture |
| Tip | The end of the last part of an arm |
| Torque | Turning force |

## Sources of the methods

Each row is one method and the published work it comes from.

| Method | Source |
|---|---|
| Clear points | J. Shi, C. Tomasi, "Good Features to Track", 1994 |
| Exact places | B. Lucas, T. Kanade, "An Iterative Image Registration Technique with an Application to Stereo Vision", 1981 |
| Neural network | [Decision 0010](../decisions/0010-locotrack-follows-the-points.md) |
| Body shapes | A. Laurentini, "The Visual Hull Concept for Silhouette-Based Image Understanding", 1994 |
| Surface | S. Gibson, "Constrained Elastic Surface Nets: Generating Smooth Surfaces from Binary Segmented Data", 1998 |
| Fewer triangles | M. Garland, P. Heckbert, "Surface Simplification Using Quadric Error Metrics", 1997 |
| Next move | J. Bongard, V. Zykov, H. Lipson, "Resilient Machines Through Continuous Self-Modeling", 2006 |
| Path | J. Kuffner, S. LaValle, "RRT-Connect: An Efficient Approach to Single-Query Path Planning", 2000 |

More sources are in the [design document](../DESIGN.md#sources).
