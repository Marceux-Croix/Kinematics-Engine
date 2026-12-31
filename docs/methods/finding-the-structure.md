# Which motor moves which part

Here the program finds out which motor moves which part, and in what order the parts are connected. Nobody tells it. It
uses only how spots on the machine (**points**) move in the pictures, before it calculates any position in space.

- A **joint** is a place where two parts move against each other.
- The joint that **carries** another joint is the one before it on the way from the base. On an arm, the shoulder
  carries the elbow.
- The **noise** is the usual error of a followed point. The program uses 0.4 pixels for pictures up to 1280
  pixels wide and more for wider ones, 0.6 at 1920 (`crates/learner/src/usual_error.rs`). With several webcams, the widest
  picture counts. A pixel is one dot of the picture.
- The **start position** is the position of the machine in the first picture.

```mermaid
flowchart LR
  A[Separate the motors] --> B[Does the point move]
  B --> C[Motors to joints]
  C --> D[Order of the parts]
  D --> E[Point to part]
  E --> F[Correct the order]
```

## Separate the effect of each motor

This step works out what one motor alone does to each point, even when other motors moved too.

**Problem.** Sometimes no pictures exist in which only one motor moved. Other motors sag or move at the same time.

**In:** the motor positions and point places in all pictures. **Out:** for such a motor, six extra positions with the
place where each point would be if only this motor had moved.

The program does this for each motor that moved alone in fewer than 4 positions. Close to the start position, the shift of a point is a smooth sum. The formula splits each shift into the part that each motor causes alone and the
part that two motors cause together:

$$
s = \sum_m \left(a_m u_m + b_m u_m^2 + c_m u_m^3\right) + \sum_{m<n} d_{mn}\, u_m u_n
$$

- $s$: the shift of the point in the picture.
- $u_m$: the turn of motor $m$, as a share of its largest turn.
- $a_m, b_m, c_m$: what motor $m$ does alone.
- $d_{mn}$: what motors $m$ and $n$ do together.

In words: the shift of a point is what each motor does alone, added up, plus what each pair of motors does together.

The program calculates the numbers $a$ to $d$ for each point in 6 rounds. After each round, pictures that are far from
the sum get less weight. The program then uses only the terms of one motor, at 30%, 60% and 90% of its largest turn, to
both sides.

Each row is one rule that decides which results are used.

| Rule | Value |
|---|---|
| A motor has an effect on a point | when the effect is more than 4 times its own usual error. Otherwise the point stays at its start |
| A place is not used | when its usual error is more than 8 times the noise |

**File:** `crates/estimator/src/separate.rs`

## Does a motor move a point?

This step answers yes, no or unclear for each pair of a motor and a point.

**Problem.** Noise and points that slip also look like motion.

**In:** the turns of one motor and the shifts of one point. **Out:** yes, no, or unclear.

1. The program describes how the point moves as the motor turns, with a smooth curve: $s = a\,t + b\,t^2$. Here $t$ is
   the turn of the motor, $s$ the shift of the point, and $a$ and $b$ are two numbers that fit the curve to the shifts.
   Shifts far from the curve count less.
2. **No:** the curve is at most 4 times the noise long (1.6 pixels).
3. **Yes:** the curve is longer, and the median distance of the shifts from the curve is less than 25% of its length.
4. **Unclear:** the shifts do not follow a curve. The point slipped or was hidden, and it says nothing about this motor.

With fewer than 4 pictures, the answer is yes when the point went farther than 4 times the noise.

**File:** `crates/estimator/src/path.rs`

## Motors to joints

This step decides how many joints there are and which motors turn each one.

**Problem.** Two motors can turn the same joint, and a motor can turn something that no camera sees.

**In:** the answers from the last step. **Out:** a list of joints with their motors, and a note for each motor that is
not clear.

1. **A motor that did not move** gets the note "this motor did not move, so nothing is known about it".
2. **Motors that always moved together** count as one, with equal shares. Their turns keep one ratio, and they never
   leave it by more than 2% of the way. The note says "this motor always moved together with another one, so the part of
   each is not known".
3. **A motor that moves fewer than 4 points** gets no joint. Before this check, the program
   [separates the effect of each motor](#separate-the-effect-of-each-motor). The note says "the camera sees nothing move
   with this motor", or "the camera sees too little move with this motor".
4. **Two motors on one joint.** They move the same points along the same paths. All of these must hold:
   - At least 8 points move with both motors.
   - More than 4 times as many points move with both as with only one of them.
   - The median shift of these points is more than 20 times the noise (8 pixels). Short paths all look the same.
   - The paths lie on each other: the median distance is less than 2.5 times the noise (1 pixel).

   The program searches the ratio between the two motors that brings the paths nearest to each other.

**File:** `crates/estimator/src/drives.rs`

## Order of the parts

This step finds which joint sits on which, from the base outward.

**Problem.** The program needs to know which joint carries which.

**In:** for each motor, the points that it moves. **Out:** for each joint, the joint that carries it, or the base.

The motor at the base of an arm moves every point. The next motor moves fewer. So the program compares these sets:

- Joint A carries joint B when A moves more points than B, and more than 4 times as many of B's points move with A as do
  not.
- If several joints carry B, the direct one is the one that is itself carried by the most others.

With equal numbers, the motor with the lower number counts as the larger one. Two joints can therefore never carry each
other.

**File:** `crates/estimator/src/structure.rs`

## Point to part

This step decides which rigid part each point is on.

**Problem.** A point close to the axis (the line that a joint turns about) hardly moves with that joint. A simple list
of motors would put it on the wrong part.

**In:** the order of the joints and the answers for each point. **Out:** one part for each point.

For each part, the program counts what speaks against it. Each row below is one kind of mismatch between what the
pictures show and what a part says, with its penalty.

| The pictures show | The part says | Penalty |
|---|---|---|
| The motor moves the point | The motor does not move this part | 3 |
| The motor does not move the point | The motor moves this part | 1 |
| Unclear | either | 0 |

The part with the lowest sum wins. With equal sums, the one nearer to the base wins. A point that no motor moves belongs
to the background and is left out.

**File:** `crates/estimator/src/structure.rs`

## Correct the order

This step repairs an order of parts that the pictures do not support.

**Problem.** A joint that turns a smooth part about its own length hardly moves any point. The sets above can then give
a wrong order. When several joints move together, only the right order explains the pictures.

**In:** a first [calculation](calculation.md) and all pictures. **Out:** a better order.

1. The program tries every simple change: a joint moves to another carrier, goes in between two joints, or changes
   places with its carrier.
2. It leaves out changes that contradict more clear evidence than the present order does. Evidence is clear when at
   least 8 points speak for "A and B lie on one chain", and more than 4 times as many as speak against it.
3. For each change it calculates the total error of the places in the pictures, with the
   [limit for bad points](calculation.md#protection-against-bad-points) of 1.6 pixels. Each point may go to the part
   that suits it best.
4. It takes the best change if this lowers the total by more than 1%, and starts again. Otherwise it stops.

**When it fails.** A joint that moves fewer than 4 points is marked as not calculated. The [checks](checks.md) then say
that the camera cannot see the part well enough. With a poor first calculation, a wrong order can win here. The program
therefore [compares the orders again](calculation.md#two-joints-in-the-wrong-order) at the end.

**Files:** `crates/estimator/src/order.rs`, `crates/estimator/src/evidence.rs`

## One joint that looks like two

Two motors on one joint can look like two joints. This step joins them again.

**Problem.** Two motors on one joint first look like two joints in a row when the paths of the points are short.

**In:** a finished calculation. **Out:** the same machine with one joint less.

The program looks for two joints in a row with different motors and of the same kind (turn or slide). Their axes must
differ by less than 6 degrees (0.105 radians) and lie nearer to each other than 3% of the machine's size. It joins them,
searches the ratio between the motors, and calculates again. It keeps the simpler machine unless two joints explain the
pictures clearly better: by 12 squared standard deviations of the point error, or by 0.5% of the whole error, whichever
is more. The [calculation](calculation.md#how-large-is-the-error-of-the-result) explains this unit.

**File:** `crates/estimator/src/merge.rs`

Next: [the calculation](calculation.md).
