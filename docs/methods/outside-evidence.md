# Facts from outside the pictures

The program can use facts that do not come from the camera: a measured length, contacts of the tip with a mark or a
table, or a relation between two axes. All of this is optional. The program first learns the machine from the
pictures, and a fact is only extra evidence next to them. The Model screen offers these helps when learning leaves a
joint unknown, and other programs can give them through the
[commands of the workbench](../guide/command-line.md#help-with-a-joint-that-stays-unknown). The program can also
[collect contacts with a table](touches.md) by itself. The Model screen and the command `touch_table` start that.
It was tested in simulation only, and the measured gain is small.

- A **joint** is a place where two parts move against each other. Its **axis** is the line that it turns about.
- The **tip** is the end of the last part.
- The **error** of a measurement is its usual size of a mistake (one standard deviation).

**Problem.** On a plain surface, the followed points slip in a similar way in many pictures. The program then finds a
wrong axis, or it stays in doubt. One camera also shows depth poorly. A ruler or a table does not have these
weaknesses.

**In:** a learned machine, its pictures and the facts, each with its error. **Out:** a better machine, its size in
millimeters, and for each fact whether it fits.

## The four kinds of facts

Each row is one kind of fact, how it is collected, and what it tells the program.

| Fact | How it is collected | What it tells |
|---|---|---|
| Length | Measure the distance between the axes of two turning joints | The first length gives the size. Each further one corrects the shape |
| Mark | Move the tip so that the same spot touches one fixed mark, in at least two different positions | All joints together must bring the spot to one place |
| Surface | Move the tip so that the same spot touches one flat surface, for example a table, at least seven times. The places must be apart, and the arm must come from different directions | All joints together must bring the spot to one plane |
| Relation | State that two axes are parallel, at a right angle, or meet | The angle or the gap between the two axes |

Nobody needs to know where the mark or the table is, or where the spot is on the tip. The tests use 5 touches of a
mark and 24 contacts with a table.

A fact about two joints holds for the start position, which is the position in the first picture. For two neighboring
joints it holds in every position.

## Steps

1. The program calculates the machine from the pictures alone.
2. It checks each fact. A fact that says nothing usable gets a reason, for example "a surface needs at least seven
   contacts".
3. It calculates the machine again with all facts, starting from the result of step 1. An axis that the contacts
   [cannot show](#an-axis-that-the-contacts-cannot-show) keeps its direction from step 1.
4. If a fact is still far off, or if the pictures fit clearly worse than in step 1, something is wrong. The program
   leaves out each fact in turn, to find the one without which the rest fits best. If this is a mark or a surface, the
   program first tries to leave out single touches, at most one in four. If that does not help, it drops the whole
   fact. It then goes back to step 3.
5. It runs the usual [checks](checks.md). Each part of the data is calculated with the same facts. If a joint that was
   learned from the pictures alone is now in doubt, the program drops the fact that fits worst and goes back to step
   3.
6. It decides for each joint whether the facts may end a doubt.

If no fact is left, the result is the one from step 1. The program reports each dropped fact with its misfit, for
example in millimeters for a length and in degrees for an angle. It also reports each dropped touch.

## The formula

The [calculation](calculation.md#what-is-made-as-small-as-possible) searches for the machine with the smallest error
$E$. The facts add one term:

$$
E_\text{all} = E + \sum_k w_k \left(\frac{d_k}{\sigma_k}\right)^2
$$

- $d_k$: how far the machine is from fact $k$. For a length it is $s\,l - m$. For parallel axes it is the sine of the
  angle between them, and for a right angle the cosine. For axes that meet it is their gap. Each touch of a mark
  counts with its distance from the mean place of all touches, and each contact with a table with its distance from
  the best plane.
- $\sigma_k$: the error of the fact. The error of a touch of a mark is a distance in space, so it is shared by the three
  directions: each direction has the error $\sigma_k/\sqrt 3$, and a touch counts as $3\,(d_k/\sigma_k)^2$.
- $w_k$: the weight of the fact, in squared pixels. See below.
- $l$: a length in the model, and $m$: the same length as measured.
- $s$: the scale, in millimeters for each unit of the model.

In words: add the squared misses of all facts, each measured in its own error, to the error of the pictures.

**The scale.** For each guess of the machine, the best scale follows directly from all lengths:

$$
s = \frac{\sum_k m_k\,l_k/\sigma_k^2}{\sum_k l_k^2/\sigma_k^2}
$$

With one length, $s\,l$ is always equal to $m$. One length alone therefore sets the size and does not change the
shape. Touches do not take part in the scale, because a smaller machine would always miss a mark by fewer millimeters.

**The mark.** For each guess of the joints, the best spot on the tip and the best place of the mark follow from linear
least squares.

**The surface.** For each guess of the joints, the program searches for the plane and the spot on the tip together:

$$
\min_{n,h,p} \sum_i \left(n \cdot M_i\,p - h\right)^2 + \varepsilon^2\,|p - p_0|^2,\qquad |n| = 1
$$

- $M_i$: the motion of the last part from the start position to contact $i$.
- $p$: the spot on the tip at the start position. $p_0$: the usual place of the spot, which is the place
  on the axis of the joint that moves this part that is nearest the followed points of the part.
- $n$: the direction square to the plane. $h$: the distance of the plane from the camera.
- $\varepsilon$: the touch error as a share of the machine's size.

In words: find the plane and the spot that bring all contacts nearest to the plane. The length of $n$ is fixed at one,
because a plane without a direction would fit everything. The last term holds the spot weakly near the machine. A
small least squares calculation finds the answer. It starts from 7 places on and around the part, because the first
low place of the error need not be the lowest one.

Six numbers are unknown here, so six contacts always fit. Only further contacts say something about the joints.

## How strong a fact is

**Relations** have a weight of 36.6 squared pixels: a relation that is off by its own error costs as much as one point
that is 6 pixels off. This is the weight that already holds the axes of gears parallel. A relation comes from how the
machine was made and has no random error, so a strong pull does no harm when it is true.

**Lengths and touches** have random errors. Their weight depends on how much the pictures really know:

$$
w = \sigma_\text{px}^2 \, q,\qquad q = \operatorname{median}_j \frac{a_j^2}{2\,v_j}
$$

- $\sigma_\text{px}$: the usual error of a point in the pictures.
- $a_j$: the [disagreement](checks.md#do-parts-of-the-data-agree) of joint $j$, the largest angle between its axis
  from all data and from a part of it.
- $v_j$: how uncertain the axis of joint $j$ is when all points have independent errors.
- $q$: how many times the pictures overstate what they know. It is at least 1, and $w$ is at most 36.6.

In words: when parts of the data disagree more than chance explains, the points slipped together. The program then
trusts the pictures less, and the facts count more. The limit for a rise of the pixel error grows with $q$ too.

With the fixed large weight, contacts with an error of 1 mm made machines worse whose pictures were good, because the
calculation then followed the errors of the contacts.

## An axis that the contacts cannot show

**Problem.** The tip can lie near the axis of the joint that turns the touching part. Turning this joint then hardly
moves the tip. The spot on the tip is not known either. So the contacts say almost nothing about this axis. But the
calculation can still tilt the axis a lot, at little cost in the pictures, to explain the errors of other joints. In a
test, the last axis of an industrial arm went from 9 to 23 degrees of error in this way. The statistics do not show
this: the pictures know such an axis poorly, so by their numbers every fact seems to hold it.

The axis keeps its direction from the pictures when

$$
r \sin 10^\circ < m
$$

- $r$: how far at most the tip is from the axis at the contacts. The tip is the
  [far end](touches.md#steps) of the followed points.
- $m$: the usual miss of the contacts, with the machine of step 1.

In words: a tilt of 10 degrees would move the tip less than the contacts miss. The miss then comes from somewhere
else.

Such an axis also does not count as held by the facts, so a doubt about it stays. The rule is only for the joint that
turns the touching part. A joint further down moves the whole part around, and the same rule there took away gains
that the contacts really give. A length or a relation that names the joint ends the rule, because it speaks about the
axis itself.

## When a fact may end a doubt

The limits of the [checks](checks.md) stay the same. A joint that was in doubt counts as learned only when all of
these are true:

- It passes all checks, with the parts of the data in agreement.
- It is not an axis that the contacts cannot show.
- The facts take away at least half of the uncertainty (variance) of its axis, in the direction in which the axis is
  least certain.
- The same holds for each joint that carries it, if that joint was in doubt too.

## Constants

Each row is one number that the method uses, and the reason for it.

| Number | Value | Reason |
|---|---|---|
| Usual error of an angle | 0.2 degrees | Usual for manufactured parts |
| Usual error of axes that meet | 0.5% of the machine's size | 2 mm on an arm of 400 mm |
| Error of a touch when no length is given | 0.5% of the machine's size | Without a size, millimeters say nothing |
| Limit for a fact | 3 times its error | Chance alone seldom goes that far |
| Allowed rise of the pixel error | $q$ times 12 squared standard deviations of the point error, and 2 more for each independent number in the facts | The same limit as for [slide or turn](slides.md#slide-or-turn), with room for several facts |
| Fewest contacts with a surface | 7 | Six always fit |
| Smallest spread of the contacts | 5% of the machine's size, in two directions | Contacts on one line do not show how the surface is tilted |
| Smallest change of the arm's direction | 15 degrees between two contacts | Otherwise a longer tip and a lower table look the same |
| Tilt that the contacts must be able to show | 10 degrees | Chosen from tests. Where the contacts gave a true gain, they missed by at most 0.12 of the distance of the tip from the axis. Where they did harm, by 0.25 or more |
| Touches that may be dropped | 1 in 4 | With more, the whole mark or surface is wrong |
| Axes that count as parallel for a length | less than about 6 degrees apart, or stated as parallel | The same as for [the size](size-and-model-file.md#one-length-gives-the-size) |

## Test

Nine simulated arms of random size with five joints each were learned from one camera, with small turns of at most 14
degrees. The points of each part slipped together by up to 1 pixel, and each point had a random error of 0.5 pixels. All
numbers are medians over the nine arms. Each row is one kind of fact. The axis error is the mean of the last two joints.
The tip error is the error of its moves in new positions, with the best size. The rows for the mark and the table also
give one length, which sets the size.

| Facts | Axis error before | Axis error after | Tip error before | Tip error after |
|---|---|---|---|---|
| 3 lengths, error 0.5 mm | 3.6 degrees | 3.8 degrees | 5.4 mm | 4.5 mm |
| 1 mark with 5 touches, error 1 mm | 3.6 degrees | 2.7 degrees | 5.4 mm | 4.6 mm |
| 1 table with 24 contacts, error 1 mm | 3.6 degrees | 2.5 degrees | 5.4 mm | 5.4 mm |
| 5 relations | 3.6 degrees | 1.4 degrees | 5.4 mm | 4.5 mm |

With relations, all five joints counted as learned on 7 of the 9 arms. Before, it was 3 or 4 joints. No joint that
counted as learned was off by more than 5 degrees.

Wrong facts were tried on four arms:

- A length that was 10% off, one of three, was never used. On one arm the program could not tell which length was
  wrong, and dropped all three.
- A mark of which two of five touches were in another place was never used.
- One contact on a thing 20 mm above the table, one of 24, was found and left out on three arms. On the fourth arm the
  program dropped the whole table.
- A wrong relation next to five true ones was always dropped, and the true ones stayed.

The program also drops true facts sometimes, when the pictures are poor: on the nine arms it dropped 4 of 27 lengths,
1 of 9 marks, 2 of 9 tables and 1 of 45 relations.

**File:** `crates/estimator/tests/outside_evidence.rs`

## When it fails

Each row is one case and what happens.

| Case | What happens |
|---|---|
| Lengths contradict each other, and the pictures do not show which one is wrong | The program drops all that can be wrong. Without any length left, it gives no size |
| The only length is wrong | The size is wrong by the same share. Nothing can show it |
| A wrong fact about a joint that the pictures hardly show | The pictures cannot contradict it, so the program uses it |
| A true fact, but the points slipped in one direction in most pictures | The pictures can seem to contradict the fact, and the program drops it |
| A level table and an upright first joint | Turning the first joint does not change the height of the tip, so the contacts say nothing about this turn |
| The tip near the axis of the last joint | The axis keeps its direction from the pictures. Another joint may then take up a part of the error |
| A length to a sliding joint | Not usable: a sliding joint has a direction but no line to measure from |

**Files:** `crates/estimator/src/assisted.rs`, `crates/estimator/src/choose_facts.rs`,
`crates/estimator/src/facts.rs`, `crates/estimator/src/fact.rs`, `crates/estimator/src/pixel_trust.rs`,
`crates/estimator/src/touches.rs`, `crates/estimator/src/touched_mark.rs`, `crates/estimator/src/touched_surface.rs`,
`crates/estimator/src/axis_gap.rs`, `crates/estimator/src/fact_reach.rs`, `crates/estimator/src/usable.rs`,
`crates/estimator/src/outside_evidence.rs`, `crates/estimator/src/yardstick.rs`,
`crates/estimator/src/weak_axes.rs`
