# Kinematics Engine Phase History

This is what was built at each stage, newest first. The program now learns simulated robot arms from webcam pictures
and moves them; closed rings of bars are only partly learned, small sliding parts do not work, and no real
machine has been driven.

A joint is a place where two parts of a machine move against each other. Its axis is the line that it
turns about. The median error is the typical one: half of the errors are smaller. Reach is the length
of the arm when stretched out.

---

## The robot hand passes its test, more kinds of webcams, safer steppers (2026-12-31)

- **Result:** the [fourth hand test](trials/hand-test-4.md) passed. All 10 runs met every limit: 12 to 16 of 16 joints, no wrong
  joint, and each fingertip that was found right within 3.42 mm. The robot hand milestone (M6) is complete in simulation.
  [Two different webcams](trials/two-different-webcams.md) learned the whole arm in 14 of 16 runs. A
  [4K webcam](trials/large-picture-test.md) hardly helps: 17 of 20 runs when it is sharp, 16 of 20 when it is cheap, and 16 of 20 with
  1920 x 1080 pixels.
- **Built:** the program holds a usual lens until the webcams are joined and the order of the joints is corrected
  ([why](methods/calculation.md#several-cameras)). Another webcam leads the calculation when the first one does not explain the pictures. A
  new [check](methods/checks.md#two-joints-that-do-not-explain-the-poses-in-which-both-moved) looks only at the poses in which
  two neighboring joints both moved. The machine goes to planned poses without waiting for the point follower
  ([next move](methods/next-move.md)). A machine whose motors only count their steps is not driven with a saved model until the pictures, or a
  person, confirm its start position, and it looks for lost steps while it is driven ([method](methods/lost-steps.md)).
- **Faults found and fixed:** in one run of the third hand test, the lens was free too early and went far away from the true one, so
  nothing was learned. While the calculation was changed, the wrong webcam led in one recording and gave a hand with wrong joints that
  counted as learned; the new check refuses such an answer. A look at a resting machine could use a picture from before it came to rest.
- **Checked:** all complete recordings of the first three hand tests, and those of the sixth final test with two webcams, were calculated
  again: no joint is wrong. All tests pass on macOS. On Linux, all tests ran before the last
  change of the calculation, and its own tests ran again after it. Windows was checked before that. The guides, the design,
  the roadmap and the method pages were compared with the code and the results. Some measured values on the pages about body shapes,
  part weights, contacts, outside facts and point following come from tests without a saved report, so they were not checked again.
- **Open:** one of four fingertips is missing in some hands; learning takes long; four-bar linkages (paused); small sliding parts;
  servos that turn more than once and MKS steppers lose their zero when switched off, and the program does not check that; no real webcam or
  motor was tried.

## Two webcams, robot hand, real devices (2026-12-31)

- **Result:** with two webcams, the [sixth final test](trials/scene-trial-exam-6.md) passed: the whole arm in all 20
  runs at recommended positions, and no wrong joint in 30 runs. With one webcam it did not pass. A robot hand with 16
  motors is learned well in most runs, but three tests did not pass
  ([first](trials/hand-test.md), [second](trials/hand-test-2.md), [third](trials/hand-test-3.md)). An
  [arm on a rail](evidence/m4-arm-on-a-rail.md) was learned with its slide in all eight runs. Work on four-bar linkages
  is paused. The state of each milestone is in the [roadmap](../ROADMAP.md).
- **Built:** [real webcams](guide/machines-and-cameras.md#real-webcams) and
  [real motors over USB](guide/real-motors.md) (Feetech and Dynamixel servos, MKS closed-loop steppers, open-loop
  steppers on a GRBL controller). They are tested with simulated devices only. For steppers without a position sensor,
  the program notices [lost steps](methods/lost-steps.md) in the pictures. New checks refuse a joint whose points drift
  along the part, two joints in an unclear order, and a finger that only one webcam sees
  ([checks](methods/checks.md)). The calculation needs half of the processor time.
- **Windows:** the program builds there with free tools, all tests pass, and an arm was learned with the neural network
  ([Windows check](evidence/p4-windows.md)).
- **Faults found and fixed:** two joints in the wrong order counted as learned; one webcam alone gave each finger of a
  hand its own size, and all of it counted as learned; the program crashed when a webcam seemed to move during the
  search; a safety review of the motor code found eight faults, for example a stepper that let go without a stop. The
  program that checks the hand tests put the learned hand at an inexact distance from the camera and made fingertips look
  worse than they were.
- **Open:** one webcam is not reliable enough; one run of the hand learned nothing because it calculated a wrong lens, and
  one did not end within four hours; one finger in an unclear order can spoil the exactness of the others; no
  real webcam or motor was tried; learning often takes longer than 15 minutes.

## M2 to M6 on the real robots' shapes (2026-12-29)

- **Result:** the first final test was not passed. From recommended camera positions, 3 of 10 runs
  learned all six joints, and no run gave a wrong answer. The second final test passed with one
  webcam and with two ([second final test](trials/scene-trial-exam-2.md)); the program was not changed during the
  test (tag `exam-2-freeze`). Finding joint limits, driving, sequences (lists of movement steps) and
  guiding by hand pass on two learned arms ([using a learned arm](evidence/m3-true-shapes.md)). The state of each
  milestone is in the [roadmap](../ROADMAP.md).
- **Built:** a neural network that follows points, on the main processor
  ([why](decisions/0010-locotrack-follows-the-points.md)); each part of
  the machine followed as one solid piece; code that looks for sliding joints, gears, motors shared between
  parts and closed loops (parts joined in a ring) in the data; outputs and inputs behind the safety
  process; add-ons (plugins) with a stable interface; several tips calculated together; a draft of the
  learned machine that takes shape while it learns; simulations with the real shapes of three arms
  and a hand, simulated four-bar rings and a small simulated machine with sliding parts.
- **Faults found and fixed:** a swaying curtain looked like a moved camera; shimmering print and
  marks in the background were followed as if they moved; two jaws driven by one motor looked like
  one slow turn, and the program reported them as learned; a hidden part was judged by points of its
  neighbor; one point far away made a part 18 m long.
- **What did not help:** six ideas for learning the last joints of smooth arms, listed in the record
  of the second final test.
- **Open:** the neural point follower on Windows; learning in busy surroundings within 15 minutes; the
  sliding parts and the roller of the small simulated machine; the four-bar rings that the program does not learn.

## M3.1 Motion control on the simulated arm (2026-12-28)

- **Result:** while you hold a control for the tip of the arm, the tip stays within 0.3 mm of its straight line.
  After you let go, a joint moves 2.9 degrees more and stops. A replay stays within 0.84 mm of
  the path that was shown by hand. A five-step sequence was built, checked, run, paused, continued
  and saved.
- **Built:** motion sequences, on-screen control of the arm, a mode of the safety process for
  guiding the arm by hand, the Sequence screen, the command-line program `arm` and the web commands.
- **Open:** the check of motion sequences with a person who is new to the program.

## M3 Limits, control and full app on the simulated arm (2026-12-28)

- **Result:** 10 of 12 joint ends were proven, within 2 degrees of the true stop and never past it.
  The table stops the search for the other two. 500 random moves gave no
  collision; 83 of them went around something. 500 of 500 random targets for the tip were reached
  with no collision. Replacing an add-on took 4 ms. Add-ons that ran forever, crashed or took too many
  resources were stopped in under 2 s.
- **Built:** the search for how far each joint can go, the move planner, collision checks, add-ons
  that can be replaced while running and replayed, and the Connect, Learn, Drive and Model screens.
- **Faults found and fixed:** the simulated table was not solid; the simulated hand and the cameras
  could block each other; a held tip motion drifted when the arm was nearly stretched out; the add-on
  time limit ran late on a busy computer.
- **Open:** the check of a simple first run with a person who is new to the program.

## M2 Accurate learning on the simulated arm (2026-12-28)

- **Result:** see the record in the [roadmap](../ROADMAP.md#closeout-records). On fifteen bare arms (no stickers or
  marks), the program reported no joint as learned.
- **Built:** gear ratios, a choice of the motor positions expected to teach the most,
  a second camera, detection of a bumped camera, removal of the slow drift of the camera focus, a
  sticker sheet, and a wide search for points that jump far.
- **What made the difference:** half of the points on the outer parts of the arm were lost in the
  first step of each swing, and a wide search now follows most of them. The calculation also dropped a
  whole part after one picture in which the point follower had taken it for something else. It now
  judges each point by its median error. Before that change, the program did not learn joint 6 with 4
  of 16 webcams. The median axis error fell from 0.39 to 0.22 degrees.
- **What did not help:** choosing the next position by how much it is expected to teach gives no better
  accuracy than random positions, for the same number of positions.
- **Faults found and fixed:** holding the gear ratios fixed hid weak spots in the data, so the
  program seemed surer than it was; the focus drift looked like gears; the program could still report
  joints of a bare arm as learned. Now it trusts no joint when most joints disagree between parts of
  the data, or when the answer misses the pictures by far more than the error of the point follower.
- **Open:** speed on a laptop, all desktop systems and the neural network point follower.

## M1 First demo on the simulated arm (2026-12-28)

- **Result:** the arm learns itself from simulated webcam pictures, the learned skeleton (lines drawn for the parts)
  lies on the arm in the pictures, and a click moves the tip.
- **Built:** the Rust code packages `mechanism`, `device`, `sim`, `estimator`, `vision`, `learner`,
  `motion`, `safety`, `session-log` and `workbench`, and the browser window in `ui`.
- **Faults found and fixed:** in the first guess of the joint order, two joints could each be taken to
  carry the other, which caused an endless loop; a joint that spins its own part got the wrong order
  (fixed with mixed motor positions); mirrored answers looked certain (each mirrored pair is now calculated and
  compared); a bare arm gave false certainty (parts of the data are now calculated alone and must
  agree); a safety stop lost the whole learning run (learning now waits and continues).
- **Limits:** one arm design was tested from pictures. The program assumes that each motor turns its
  joint one to one, and it does not handle play in gears. Both were left for accurate learning.

## M0 Feasibility in simulation (2026-12-28)

- **Result:** the method works well enough to go on ([decision 0002](decisions/0002-m0-go.md)). From exact point
  positions on 40 random arms that the program had not seen, the median axis error was 0.07 degrees. From a cheap
  webcam (simulated, with noise, blur and unstable focus) on the desktop arm, it was 0.31 degrees.
