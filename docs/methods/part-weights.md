# The weight of each segment

The program finds how the weight is spread over the parts of a learned machine, from values that the motors already
report. No sensor is added.

**This method was tested in simulation only. How accurate it is on a real arm is not known.**

**Problem.** A camera cannot see mass. A motor can: it must push against gravity, and the push depends on the weight and
on where the weight sits.

**In:** the learned model, the up direction with its uncertainty, limits for the joints, a test that says which
positions are allowed, speed and torque caps, and motors that report load or electrical power. Optional: a known weight
and the rated torque of motors.

**Out:** one entry for each segment (the part that one joint adds): its weight and the place of its center as far as
they can be told, each with its uncertainty, or the reason why not. Also the torque that gravity asks of each motor in
any position, and the sums of values that the readings can tell.

## What can be told

A **moment** is a weight times the distance of its center from a point. A part has four unknowns: its mass, and the mass
times the place of its center along x, y and z. The torque of a motor against gravity is a sum of these unknowns, each
times a number that follows from the shape of the model alone. So the unknowns are found by least squares (the values
that make the squared errors smallest).

Not all unknowns can be told apart. For example, on an arm of turning joints, no torque depends on the mass of the last
part alone: only on its moment. A singular value decomposition (a method that lists the directions that the data does
and does not feel) finds the sums that the readings can tell. The program reports only these. It gives the weight of one
segment only when its standard deviation is under 20% of the value. Two neighbors of which neither tells anything on
its own get one entry, with no guess. Expect many entries that give only two moments and no weight.

## Steps

1. **Plan.** The joints are measured one at a time, from the last to the base. Only that joint moves. The plan tries 600
   random positions for each joint. It keeps the allowed ones where the joint lifts the most. This also tilts a joint
   that spins a part about its own length, with the joints before it. Of many sets of these positions, it takes the set
   whose smallest singular value is the largest. A joint whose axis stays upright lifts nothing. The program leaves it
   out, with that reason. It does the same when the joint lifts less than a 5 degree slope would give, or when no
   allowed position leaves room to move it.
2. **Read**, in one of two ways (below).
3. **Solve after each joint.** All readings so far are solved together. This is the same as solving the new segment with
   the farther ones known and their uncertainties carried along. The caller gets the entry at once, so that a window can
   show the segments one by one.
4. **Check.** At the end all readings are solved once more. The joints nearer the base also feel the farther segments.
   A value that moved by more than twice the joint standard deviation is reported as a difference.

### Way A: hold still

For motors that report load (a fraction of the rated torque). The joint comes to the position from below, then from
above. Static friction stays in the load and points the way of the last move, so the middle of the two loads is free of
it.

The unit of the load is unknown when the rated torque is unknown. Then the masses come out only in proportion to each
other. With a known weight fastened near the tip for a first pass over some positions, each motor that carries the
weight gets its unit, and the masses come out in kilograms.

### Way B: lift and lower

For motors or drivers that report electrical power. The joint lifts and lowers its part through a small arc at a slow,
constant speed. Let $H = (P_\text{up} - P_\text{down}) / 2$, where $P$ is the mean power in the middle of the arc.

$H$ holds the work against gravity, which is the torque times the speed. Friction and heat that are equal both ways drop
out. But a servo draws more current when friction adds to the weight than when friction helps, so a part of its heat
stays in $H$. That part does not depend on the speed. So the joint runs at two speeds, and the torque is

$$
\tau = \frac{H(v_2) - H(v_1)}{v_2 - v_1}
$$

In words: the torque is how fast the half difference grows with the speed. With only one speed, the torque is $H / v$,
which is right for a stepper with a constant-current driver, but too large for a servo. Such a stepper draws almost the
same current at rest, so holding still shows nothing, but lifting does. This way gives newton meters without a known
weight.

### Why all joints are solved together

Solving each segment with the farther values fixed would freeze their errors into the segments near the base. A joint
least squares solution weighs each reading by its own uncertainty and keeps the links between the values.

## A weight for each part alone, as an estimate

The readings mostly tell moments and sums over neighbors, not the weight of one part. With the
[solid shape](body-shapes.md) of each part, the program can also estimate the single weights. It adds two guesses to
the least squares solution, each with a wide error, because both assume even material:

- The center of the weight is near the middle of the shape. Usual error: 0.35 of the spread of the shape (the root of
  the mean square distance of its material from the middle), in each direction.
- Parts of the same volume weigh about the same. The common density is one more unknown. Usual error: 60% of the weight.

The result is an estimate, not a measurement, and it is marked so. When its standard deviation is over 50% of the
value, it is marked as a guess, with the reason.

The estimate goes into the model file and the robot files (URDF and MuJoCo) only for a part with a solid shape, and only
when the model has its real size and the weights are in kilograms. It goes with the center of the weight and the moments
of inertia (how hard the part is to turn), which come from the shape and even material. A comment in the robot files
says that the weight is estimated or guessed. A new size of the machine removes the weights, because they were
calculated with the old one.

Both errors come from the published weights and centers of the parts of two real arms (SO-101 and CR10). On other
machines they can be larger, for example when a motor sits at one end of a long hollow part.

## In the program

The command `weigh_parts` runs the steps above as one job on the motors. The window has it as the row **Weigh the
parts** on the Model screen.

**It refuses**, with the reason, when:

- the area is not confirmed clear, the machine does not rest, another job runs, or the program still calculates the
  machine;
- the model has no size, a joint is not learned, or there is a closed loop;
- which way is up is not known (the model has no camera);
- it is not known how low the machine can go, or the machine touches something where it is;
- the motors report neither load nor power. All motors must report load, or all must report power.

**Way.** Motors that report load hold still. Motors that report only power lift and lower.

**Safety.** Speed is at most 0.6 radians per second, and torque at most 0.7 of the rated torque. Positions come from
the same contact check as planned moves, with the floor and the marked boxes, and the way between two positions is
planned. The safety process watches as always. Stop ends the job at once. The motors get their own limits back.
The contact check does not know the shape of the known weight, so use a small one and fasten it tightly.

**Unit.** With load readings, the program knows no rated torque. The person can type a known weight into the window.
The program then asks to fasten it, waits for it, and waits again until it is off. Without one, it shows each part as
a share of the whole and writes no weights into the model.

**Up direction.** It is the z axis of the model. Its usual error is taken as 5 degrees with two cameras or more and 15
degrees with one. These two numbers are chosen, not measured.

**Results.** Each segment shows when its joint is done. At the end each part has its estimate, marked as an estimate or
a guess, with the reason. After success in kilograms, the model holds the weights of the parts with a solid shape, so
the saved files carry them. A new size, a new learning run or a new calculation of the machine removes them.

**This was tested in simulation only. How accurate it is on a real arm is not known.**

## Gravity, size and model errors

- The up direction is only roughly known ([size and model file](size-and-model-file.md#up-and-down)). Two small tilts are
  unknowns too, held to the given uncertainty. When the readings tell the direction better than that, the result says so.
- A model without a real size gives proportions only, unless a known weight is used.
- A learned axis that is wrong makes the numbers wrong. The stated uncertainty of the axes is added to the expected
  error of each reading, so weakly told sums are dropped instead of guessed.

## Constants

Each row is one fixed number and why it has that value.

| Constant | Value | Reason |
|---|---|---|
| Positions for each joint | 12 | More than the unknowns that one joint adds, and a few minutes on a real arm |
| Back-off before a reading | 0.08 radians | Far enough to turn the friction around |
| Arc on each side | 0.2 radians | Small enough that the torque hardly changes in the middle |
| Speeds | 0.2 and 0.6 radians per second | Slow, and far enough apart to see the growth |
| Least speed of a motor that moves with others | 0.05 radians per second | The safety process takes a motor under about 0.02 for a blocked one |
| Step of the check along an arc | 0.05 radians | Short enough that no thin box fits between two checks |
| Least error of a reading | 1% of the usual torque | Friction and play never drop out fully |
| A sum counts as told | data 5 times stronger than the wide expected size | Keeps out directions that only noise or model errors feel |
| Weight of one segment is given | standard deviation under 20% | A wider value is not useful |
| A difference is reported | more than 2 joint standard deviations | About 1 false report in 20 |

## Results in simulation

Median error of the gravity torque in 200 new positions, as a percentage of the largest torque of that joint. Joints
are numbered from the base. Joint 1 turns about the vertical and has no torque. A `*` marks a joint that carries under
5% of the torque of the most loaded one. The goals (under 5% for Way A, under 10% for Way B) are **missed on several of
these small joints**. The simulator gives every motor the friction and power noise of the largest motor, which hides a
small torque. Real wrist motors are smaller, but this was not measured.

Each row is one simulated arm and one way.

| Arm and way | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|
| SO-101, hold, weight | 0.0 | 0.1 | 0.3 | 2.1* | 3.1* |
| TM12, hold, weight | 0.1 | 0.4 | 1.0* | 4.1* | none |
| CR10, hold, weight | 0.2 | 0.4 | 0.7* | 1.9* | none |
| SO-101, move, servo | 3.3 | 4.3 | 7.6 | 45* | 71* |
| SO-101, move, stepper | 3.0 | 3.7 | 7.3 | 49* | 54* |
| TM12, move, servo | 2.9 | 9.5 | 26* | 56* | none |
| CR10, move, stepper | 2.4 | 4.2 | 29* | 23* | none |

One run of Way B changes with the sensor noise. In six runs of the SO-101 servo with other noise, joints 2 to 4 stayed
under 6%.

### Weight of each part alone

The shapes were found from simulated pictures. The torques came from the published weights and centers, with an error
of 1% or 5% of the usual torque. Each value is the estimate divided by the published weight, for four runs in different
rooms (one or two webcams). Part 1 is the first moving part, and `g` marks a guess.

| Arm | 1 | 2 | 3 | 4 | 5 | 6 |
|---|---|---|---|---|---|---|
| SO-101 | 2.4 to 2.6 g | 1.3 to 1.7 | 1.1 | 1.1 to 1.2 | 0.8 | 2.7 to 3.2 |
| CR10 | 1.6 g | 1.3 to 1.4 | 0.8 to 1.0 | 1.2 to 1.3 g | 0.7 to 0.9 | 2.0 to 2.4 g |

- Most parts are within about 40%. The last part of the SO-101 weighs 12 g, and the estimate says 32 to 38 g.
- Every published weight is within 1.7 of the stated standard deviations. This check is weak, because the two usual
  errors come from the same two arms.
- The first part gets only its volume as evidence, because its joint turns about the vertical.

`cargo run --release -p body --example weight_trial -- so101 bookshelf 2 1280 120 0.5 5 1` repeats one run.

More findings:

- **No segment got a weight of its own.** On chains of turning joints, the weight of one part mixes with its neighbors.
  TM12 and CR10 give one or two moments for each segment. SO-101 gives the moments of its last part and combined entries
  for the others.
- Way B is less accurate because friction that differs up and down does not drop out, and because of the gear losses.
- Model axes that are off by 0.5 or 2 degrees (SO-101, holding): joints 2 to 4 stay under 1%, joints 5 and 6 under 8%.
- An up direction that is off by 5 degrees and taken as exact spoils the result. In seven runs with other sensor noise,
  joints 2 to 4 were between 3% and 64% off, and the misfit was 2.3 to 10. With the 5 degrees given as its
  uncertainty, the readings find it, and joints 2 to 4 stay under 1%.
- The simulated load is exact except for static friction, noise and coarse steps. So the results of holding are better
  than a real servo will give.

## When it fails

- Motors that report neither load nor power: the program refuses.
- A joint whose axis stays upright, such as the base of most arms: its segment is not measured.
- Closed loops of parts (four-bar linkages) are refused.
- A center on the axis of its joint gives no torque. The entry then gives a moment near zero.
- Gearboxes with high friction that differs up and down, springs, counterweights and cables add torque that is not in
  the model. A large misfit is the sign.
- A servo whose reported load is its own estimate, not a measured current, may be far from the truth.
- A plugin driver cannot report power yet.

## Files

`crates/weights/src`: `gravity.rs` (torque of gravity), `fit.rs` (least squares), `weights.rs` (result), `segments.rs`
(entry for each segment), `middle.rs` and `estimated.rs` (weight of each part alone), `plan.rs` (positions),
`moves.rs`, `holding.rs`, `moving.rs`, `runner.rs`. Simulated readings: `crates/sim/src/sensors.rs`. In the program:
`crates/workbench/src/weighing` and `crates/workbench/src/arm/weighing.rs`.
