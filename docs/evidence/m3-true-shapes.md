# Using a learned robot arm (2026-12-29)

The program learned two simulated robot arms, the SO-101 and the CR10, and then moved them. It never hit anything
and never moved past a joint's stop, but positions measured through the camera missed the 2% limit on the CR10
(2.60%).

Both arms have the shapes of the real robots. The CR10 carries a gripper (a two-finger hand). A **joint** is a place
where two parts of the arm move against each other. The program learned all six joints of both arms.

## Results

Each row is one check. Misses are the distance between where the tip of the arm should be and where it went, as a
share of the arm's length when stretched out. The median miss is the typical one: half of the misses are smaller.

| What was checked | SO-101 | CR10 with gripper |
|---|---|---|
| Joints learned, in the right order | 6 of 6 | 6 of 6 |
| Time to learn, two webcams, busy server | 33 minutes | 28 minutes |
| Joint stops found | 6 stops, each 2.0 to 2.2 degrees before the true one | none found |
| Moves past a stop | never | never |
| Contacts in 4,000 random moves | 0 | 0 |
| 20 random targets, median miss | 0.27% | 0.72% |
| 20 random targets, worst miss | 0.87% | 1.13% |
| The same targets measured through the camera, median miss | 0.59% | 2.60% |
| The same targets measured through the camera, worst miss | 1.30% | 3.80% |
| Each joint moved alone, both ways, with on-screen controls | 12 of 12 moved | 12 of 12 moved |
| How close to rest each joint came after you let go | within 0.17 degrees | within 0.29 degrees |
| Tip moved in the three directions of space | straight | straight |
| A list of 5 positions run in order, worst position | 0.53% | 0.86% |
| A path shown by hand and played back, worst miss | 0.98% | 1.90% |
| Time from Stop to standing still (no motion after) | 55 ms | 60 ms |
| A move before you confirm that the area is clear | refused | refused |

These checks belong to two stages of [the roadmap](../../ROADMAP.md): using the learned arm (M3), and driving and
teaching it (M3.1). Each requirement is written out in [the design](../DESIGN.md).

## Joint stops

To find where a joint stops, the program turns it until it meets a stop, the arm itself, the table, or half a turn.
It records a stop only when it met the joint's own stop.

On the SO-101, joints 1, 5 and 6 reach both stops. Joints 2, 3 and 4 meet something first. The CR10 has its stops at
359 degrees, so no joint gets there: joint 1 keeps to half a turn, and the others meet something first.

## Why the camera measurement missed

The program's picture of where the webcam stands is slightly wrong. Measured from the webcam's position, this small
error moves all targets together. For the CR10 the median miss is then 2.6% of arm length, over the limit of 2%.

This matters only when a target is given by its position in the room relative to the webcam, which no function of the
program does. A click in the picture landed 1.0 to 1.4% of arm length from the clicked position on the CR10, and 0.4
to 0.6% on the SO-101.

## How the misses were measured

- **Targets and lists of positions.** The learned arm is laid on the true one by the lines that joints 1 and 2 turn
  about. The size comes from the distance between the lines of joints 2 and 3. A person gives the program the same
  with one length measured on the arm. Each target is then a position relative to the base of the arm.
- **Through the camera.** The learned arm and the true arm are laid on each other by the position of the first
  webcam. The size comes from its distance to joint 2.
- **Contacts.** 4 test runs, each with 500 random joint targets and 500 random tip targets that the path planner
  accepted. 50 positions were checked along each move, against the true shapes and the table.

## Conditions

The whole program ran on a server, with the safety process (the only part that can drive the motors) and the live
connection to the window. Two simulated cheap webcams (with noise, blur and unstable focus) stood at directions 20
and 80 degrees around the arm, 25 degrees up, 2 arm lengths away. The program had no description of the arm. All
checks used what it learned in that run. A script pressed the same buttons as the window does.

## Reproduce

Start the program, then learn and check:

    workbench --port 8741 --motors sim:so101 --camera sim:20:25:2-poor --camera sim:80:25:2-poor

The tests in `crates/motion`,
`crates/control`, `crates/sequence` and `crates/learner/tests/limits.rs` check the same rules on smaller cases.
