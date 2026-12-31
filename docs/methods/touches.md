# Gentle contacts with a table

After learning, the program can touch the table with the tip of the machine, many times and gently. The contacts are
[facts from outside the pictures](outside-evidence.md) that make the learned model a little more exact. No sensor is
needed: the motors feel the table.

This was tested **in simulation only**. How exact the contacts are on a real arm is not known. The measured
[gain is small](#test).

- A **joint** is a place where two parts move against each other. Its **axis** is the line that it turns about.
- The **tip** is the far end of the last part.
- The **lag** of a motor is how far it is behind its goal.
- The **size** of the machine is the length of its stretched chain of parts.
- The **error** of a measurement is its usual size of a mistake (one standard deviation).

**Problem.** One camera shows depth poorly, and points on a plain surface slip. A table does not have these
weaknesses. But the program does not know how high the table is, and its model is not exact yet.

**In:** the learned machine with the ends of its joints, a height above which everything is free, and a permission.
**Out:** the positions of all motors at each contact, and a reason for each contact that failed.

```mermaid
flowchart LR
  A[Plan] --> B[Go above the place]
  B --> C[Lower slowly]
  C --> D{Pushed back}
  D -->|no| C
  D -->|yes| E[Up a little, touch again]
  E --> F[Up]
  F --> B
```

## In the program

The Model screen offers **Touch the table** as an advice and under **More ways to help**, after a second look at the
joint and before it asks a person for facts. The command `touch_table` does the same.

- A person confirms first that only the table is near the machine.
- The speed is 0.4 radians per second, the torque 70% of the rated torque, and there are at most 16 contacts. At the
  end, also after a failure or Stop, the motors get their own limits back.
- The free height is the lowest place that the machine reached while it learned. Without it, or with marked boxes,
  the program refuses, because the run does not look for boxes.
- With at least 7 contacts, they become one fact, which takes the place of an earlier one and can be removed. With
  fewer, nothing changes, and the program says why.
- Stop ends the run at once, and no contact is kept.

The advice comes once for each learning run. It does not come for a model that is too uncertain, or when no joint in
doubt carries the tip.

## The permission

Nothing moves without it. The caller must state all of these:

- A person has confirmed that only the table is near the machine.
- The largest speed of a motor, and its largest share of the full torque (turning force).
- The largest number of contacts.

## Steps

1. The program finds the spot that touches: the seen point on the last part that is the farthest from the joint before
   it. A point that stands alone does not count, because it can be wrong. A part with fewer than 4 seen points uses the
   end of its rough bar instead. [Planning](planning.md) uses the end of that bar as the tip. When a joint follows the
   part, such as the joint of a gripper, the bar reaches to that joint, and the seen points can reach farther.
2. It calculates from the uncertainties of the model how far the tip can be from where the model puts it. Every free
   move keeps more space than that, the **clearance**. If it is too large, nothing moves.
3. The first contact is searched from the height that is known to be free. The program lowers the tip where it can go
   down the farthest, at up to three places. Each search goes at most half the size below its start.
4. With the height of this contact, it plans all others. Each one begins two clearances above the table.
5. For each contact it [plans a free way](planning.md) and goes there. If something holds a motor on the way, the
   machine stops and the run ends.
6. It lowers the tip straight down and slowly, until it feels a push. It stops at once, goes up a little, and touches
   again at half the speed. The second touch counts.
7. It goes straight up and on to the next place.

The program never assumes that the table is where the model says. The tip goes down slowly all the way from two
clearances above, and it goes on for two clearances below.

## How a contact is felt

A push on the tip holds the motors back, each one in proportion to how far it moves the tip. The program compares
the lag of each motor with the lag a little higher up, where nothing touched. Friction is already in that lag:

$$
c = \frac{\sum_i r_i\,\Delta_i}{\sqrt{\sum_i r_i^2}}
$$

- $r_i$: how far the tip rises when motor $i$ turns by one radian.
- $\Delta_i$: how much the lag of motor $i$ has changed.
- $c$: the part of all changes that looks like a push on the tip from below.

In words: add up the changes, and count each motor by how much the tip pushes on it. When $c$ is above a limit, and at
least 60% of the whole change follows this proportion, in three control cycles in a row, the tip touches something. A
control cycle is 0.02 seconds.

If all motors report their load, the program calculates the same sum from the loads. The first of the two that
passes its limit counts.

When the motors change a lot but not in this proportion, something pushes on another part. The machine then stops and the
run ends.

## How the places are chosen

The program tries many random positions. One stays when all of these are true:

- The tip is the lowest part all the way down, with space under the others.
- The machine touches nothing there, as the [contact check](planning.md#check-for-collisions) says.
- The motors can lower the tip straight, and the tip moves well when they turn.
- The table comes from a direction, as the tip sees it, that is at most 25 degrees from the middle one.

From these it takes one after another, each time the one that says the most about the axes. For this it calculates how
the height of the tip changes with each error of each axis, and also with the height and the tilt of the table and with
the spot on the tip. These are not known either. A contact is worth much when it shows something about the axes that the
table and the spot cannot explain. In the literature this is called a D-optimal choice.

This spreads the places and the directions of the arm without a separate rule for each. In the test of the plan, the two
most different directions were more than 15 degrees apart, as the [calculation](outside-evidence.md#constants) needs.

## Constants

Each row is one number that the method uses, and the reason for it.

| Number | Value | Reason |
|---|---|---|
| Clearance | 2 times the error of the tip, at least 2% of the size | Larger than the model is wrong. An axis with no known error counts as 2.9 degrees off, and a place with no known error as 1% of the size |
| Largest clearance | 10% of the size | With more, the machine must be learned better first |
| Space under the other parts at a contact | 2% of the size | Parts near the tip share most of its error |
| Speed on the way down | 2.9 degrees (0.05 radians) per second for each motor, and 2% of the size per second for the tip | The force grows while the program notices the contact |
| Limit of the sum of lags | 0.7 degrees (0.012 radians) | More than the friction of one motor adds when it turns around |
| Limit of the sum of loads | 10% of the full torque | The same, for cheap load readings |
| Push on another part | 3 times the limit, with less than 60% in the proportion of the tip | Friction of several motors reaches twice the limit |
| Held on a free way | 1.7 degrees (0.03 radians) of lag without motion for 0.16 seconds | Less than the 2.9 degrees at which the [safety process](safety-process.md) stops |
| Rise of the tip | at least 45% of the size for one radian of all motors together | Otherwise the motors press hard before they feel it. Together with a lower limit of the lags, this lowered the largest force on the industrial arm from 180 to about 60 newtons |
| Largest angle from the middle direction | 25 degrees | A real tip is not a point. From very different sides another spot of it touches |
| Smallest distance between two contacts | 4% of the size | Contacts at one place say the same |
| Agreement of the two touches | 1% of the size | More means that something moved or gave way |
| Error given to the calculation | 0.2% of the size | 1 mm on an arm of 500 mm, as in the test |

## Test

Arms with the true shapes of an SO-101 (reach 0.4 m) and a CR10 (1.3 m) were learned from one camera, with small turns of
at most 14 degrees. The points of each part slipped together by up to 1 pixel, and each point had a random error of 0.5
pixels. The machines then touched a simulated table that was tilted by half a degree, with waves of 0.3 mm. The
[simulated gears](simulator.md#motors) gave way, had free play and friction, and the positions came in 4096 steps for
each turn. Each run had up to 16 contacts.

Six machines of each kind were tried. They differ in the followed points and in the place of the camera. All numbers are
medians. "Tool" is a pointed tool of 12 cm on the CR10. "More pictures" means that the program learned from 12 more
positions first, which it chose as in [choosing the next move](next-move.md). The tip error is the error of its moves in
new positions, with the best size.

| Machine | Machines that touched | Axis error, all but the last axis | Axis error, last axis | Tip error |
|---|---|---|---|---|
| SO-101 | 6 of 6 | 0.75 to 0.99 degrees | 3.9 to 1.6 degrees | 3.4 to 2.9 mm |
| SO-101, more pictures | 6 of 6 | 0.31 to 0.32 degrees | 3.1 to 1.8 degrees | 1.33 to 1.27 mm |
| CR10 | 4 of 6 | 2.4 to 1.8 degrees | 9.5 to 9.5 degrees | 13.6 to 10.9 mm |
| CR10 with tool | 4 of 5 | 1.6 to 1.5 degrees | 2.9 to 2.9 degrees | 13.7 to 11.0 mm |
| CR10 with tool, more pictures | 3 of 5 | 1.3 to 0.42 degrees | 3.2 to 3.2 degrees | 6.9 to 5.3 mm |

| Machine | Error of a contact | Largest force | Simulated time |
|---|---|---|---|
| SO-101 | 0.75 mm | 1.5 N | 5.8 minutes |
| CR10 | 1.4 mm | 50 N | 5.7 minutes |
| CR10 with tool | 0.7 mm | 57 N | 5.6 minutes |

The error of a contact is the distance of the spot from the best plane, calculated with the true machine.

**The gain is small.** The tip error fell by 5% to 23%. The 12 more pictures alone lowered it far more, from 3.4 to 1.3 mm
on the SO-101 and from 13.7 to 6.9 mm on the CR10 with the tool. So the program should first take the pictures that
teach the most, and touch the table after that.

**Why it is small.** The same contacts without any error gave nearly the same result, for example 2.85 instead of 2.90 mm.
So the exactness of the contacts is not the limit. One contact is only one number, and six numbers go to the plane and to
the spot on the tip. Ten numbers are left for about 24 unknown numbers of the axes.

**The last axis.** On the CR10, the tip lies close to the last axis. Turning this joint hardly moves the tip, so the
contacts cannot show the axis. It [keeps its direction from the pictures](outside-evidence.md#an-axis-that-the-contacts-cannot-show),
with and without the tool. Without this rule the calculation tilted it to explain other errors, from 9.5 to 22.7
degrees. The other axes of the CR10 then gained a little more (1.4 degrees instead of 1.8), but the tip error was
larger (12.9 mm instead of 10.9 mm). On one of the four CR10 machines the contacts are now left out, because a joint
that was learned would be in doubt with them. On the SO-101, the last joint moves a jaw whose end is far from the
axis, and there the contacts help. In 5 of 12 runs with the SO-101 they ended the doubt about this joint, and its error
was then at most 2 degrees. No joint that counted as learned after the contacts was off by more than 5 degrees.

## Why the tip does not go to one spot in the picture

Without a table, the tip could go to one pixel of the picture from several directions. One camera sees only a ray there,
so the distance stays open, but the ray is the same each time. This was measured before anything was built. Twelve
machines of each kind learned from 12 more positions, chosen in one of four ways. Each row is one way. The axis error is
the mean of all axes.

| 12 more positions | SO-101: axes | SO-101: tip | CR10: axes | CR10: tip |
|---|---|---|---|---|
| None | 1.15 degrees | 3.0 mm | 3.1 degrees | 13.5 mm |
| Random | 1.24 degrees | 1.9 mm | 3.8 degrees | 9.3 mm |
| Those that show one axis the best | **0.74 degrees** | **1.3 mm** | **2.4 degrees** | **6.7 mm** |
| Tip at one pixel, random | 1.14 degrees | 2.5 mm | 2.9 degrees | 9.3 mm |
| Tip at one pixel, those that show one axis the best | 0.84 degrees | 1.9 mm | 2.5 degrees | 10.1 mm |

The program already chooses positions in the third way. Holding the tip at one pixel only takes away freedom, so it was not
built.

**Files:** `crates/touch/examples/touch_trial/main.rs`, `crates/touch/examples/same_pixel/main.rs`,
`crates/touch/tests/table.rs`

## When it fails

Each row is one case and what happens.

| Case | What happens |
|---|---|
| No permission, or a model that is too uncertain | Nothing moves |
| A motor only counts its steps, such as an open-loop stepper | Nothing moves, because the motor would not notice that it presses on something |
| The tip cannot be the lowest part, as on some models of the industrial arm | Nothing moves: "no position above the surface can be reached with the tip as the lowest part" |
| No table below the first three places | The run ends: "there was no surface where the tip came down 3 times in a row" |
| A thing lies on the table | If it is higher than 1.5 clearances, the contact is left out. A lower one can stay in, and the [calculation](outside-evidence.md#steps) then looks for contacts that do not fit |
| The first contact was on a thing | When the next three places have nothing at that height, the run ends |
| Something is in a free way | The machine stops when a motor is held, holds its position, and the run ends |
| Another part touches | The machine stops and the run ends. A part right next to the tip, such as the second finger of a gripper, feels the same as the tip. The program then keeps a wrong contact |
| The two touches differ | The contact is left out |
| The last joint turns the tip about a line close to it | The contacts cannot show this axis. It keeps its direction from the pictures, and a doubt about it stays |
| A soft or slippery table, a tip that bends | Not tested |

**Files:** `crates/touch/src/runner.rs`, `crates/touch/src/plan.rs`, `crates/touch/src/worth.rs`,
`crates/touch/src/descent.rs`, `crates/touch/src/feel.rs`, `crates/touch/src/travel.rs`,
`crates/touch/src/machine.rs`, `crates/touch/src/motors.rs`, `crates/touch/src/far_end.rs`,
`crates/touch/src/uncertainty.rs`, `crates/touch/src/allowance.rs`, `crates/touch/src/report.rs`,
`crates/touch/src/error.rs`, `crates/touch/src/ready.rs`, `crates/workbench/src/helps/table.rs`,
`crates/workbench/src/helps/contacts.rs`, `crates/workbench/src/arm/helps_table.rs`,
`crates/mechanism/src/far_point.rs`, `crates/estimator/src/weak_axes.rs`
