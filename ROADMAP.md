# Kinematics Engine Development Roadmap

The program learns simulated robot arms from webcam pictures and can move them: with two webcams of 1920 x 1080 pixels
at recommended positions, it learned all six joints in all 20 runs of the sixth final test, and in 16 of 20 with one. A
robot hand with 16 motors met every limit in all 10 runs of its fourth test. The program
is not finished: closed rings of bars are only partly learned, small sliding parts do not work, and no real machine has
been driven.

**Complete** means that every pass condition is met. **PARTIAL** means that much of the work is done,
but not every condition is met. **IN PROGRESS** means that work is going on now. A dash means that
work has not started.

## Phases

Each row is one milestone (stage of work), with what it must do to pass.
The letters and numbers in brackets are the requirement numbers in [the design](docs/DESIGN.md).

A joint is a place where two parts of a machine move against each other, and its axis is the line it
turns about. Reach is the length of the arm when stretched out. The median error is the typical one:
half of the errors are smaller.

| Milestone | Name and content | Passes when | Status |
|---|---|---|---|
| 0 | **Project setup:** documents and code folders | The setup is in place | Complete |
| M0 | **Can it work at all?** Learn simulated arms without calibrating the camera, test point following on simulated or downloaded video, and try it on LeRobot recordings (public recordings of real robot arms; the LeRobot trial does not count for passing) | Median axis error at most 1.5 degrees on simulated 720p video with no lens data; followed points stay on the right part in three 30-second clips of arms with the real robot's shape, simulated or downloaded (decision 0006); one camera compared with two, and arms without stickers compared with arms with stickers | Complete |
| M1 | **First demo:** the safety process, the session record, one real arm and a plain window | Correct joint order; the learned skeleton lines up with the arm by eye; the tip reaches clicked places within 5% of reach; only the safety process reaches the motors (S1), it stops them fast (S2), nothing moves before the user allows it (S3), Stop works on every screen (U3), and the main program names no machine (P5) | Complete |
| M2 | **Accurate learning:** the same arm, the point tracker converted to ONNX (a file format for neural networks), no settings to type | Finds the motors, the structure, the joints and their axes, and the tip position (L1 to L5); says what it does not know (L9); works with a cheap webcam (C2) and notices a bumped one (C4); runs on an everyday laptop (P1), with no network (P2), on macOS, Windows and Linux (P4) | PARTIAL |
| M3 | **Limits, control and the full app:** find how far each joint can go, move the arm safely, finish the window | Finds how far each joint can move (L6) and does not hit itself (L7); moves to targets on safe, smooth paths (K1 to K3); add-ons can be replaced while running, cannot harm the program and can replay sessions (E2, E4, E5); first run in five clicks (U1), one main action on each screen (U2) | Complete |
| M3.1 | **Driving and teaching:** on-screen controls for joints and tip, motion sequences (lists of movement steps), teaching by guiding the arm by hand | Moves by on-screen controls (K4), runs motion sequences (K5) and repeats a motion shown by hand (K6) | Complete |
| M4 | **A different machine:** another family of motors and another shape | No changes to the core code; the program's hardware interface takes anything that moves or acts and any sensor that the machine has; sliding joints, and motors that do not move one joint each, are found from the data; a better camera gives a better result (C3), no graphics card is needed (P3), a second motor family needs no core changes (E1), and add-ons are easy to write (E3) | PARTIAL |
| M5 | **Four-bar linkage:** a closed ring of parts with one motor, where the other joints follow (passive joints) | Predicts the joints with no motor of a four-bar ring within 2 degrees (L8) | PARTIAL |
| M6 | **Robot hand:** one motor for each joint, at least 12 joints, two webcams | Fingertip error at most 5 mm | Complete |
| M7 | **Hand moved by cords (tendons):** learn how the motors move it, and how it touches things | Research; target set after M6 | - |
| M8 | **See and handle objects:** webcams find objects around the arm, then the arm picks them up and places them | Finds objects (V1), picks and places them (V2) and does not hit them (V3) | - |
| M9 | **Learn by watching:** a person does a task in front of the webcam, then the arm repeats it | Repeats a task after watching it once (V4) and shows what it understood (V5) | - |
| M10 | **Legged robot, for example a quadruped:** four legs on one body. First the body is held on a stand and the program learns the legs. Then the robot stands and walks | On the stand: finds every leg and its joints, with nothing stated wrongly, and says how many webcams it needs. Standing and walking: research; target set after the stand test passes | - |
| R1 | **Real arm:** real cameras and motors connected through the same interfaces | The checks of milestones M0 to M9 that apply pass again on a real arm, with no changes to the core code | - |

### Dependency Graph

An arrow points from a milestone to the one that needs it.

```
Phase 0 -> M0 -> M1 -> M2 -> M3 -> M3.1 -> M4 -> M5 -> M6 -> M7
                                           |
                                           +-> M8 -> M9 -> R1

M6 -> M10
```

---

## Results by date

Each record gives the result of one milestone on one date. The newest state is in the table above.

All results come from simulation. A "cheap webcam" is simulated, with noise, blur and unstable focus.

Records of 2026-12-28 that do not say "real robot's shape" used a simulated arm covered with dark marks that the
program could follow like tracking dots. They show that the method works with clear marks, not how well it learns an
arm that looks real. The first results on real robot shapes are in
[the scene trial findings](docs/trials/scene-trial-findings.md).

- **M0 (can it work at all?), 2026-12-28, PARTIAL.**
  - Works: median axis error 0.31 degrees from a cheap 720p webcam with no lens data (limit 1.5).
    One camera was compared with two, and bare, detailed and stickered arms were compared
    ([decision 0002](docs/decisions/0002-m0-go.md)).
  - Still to do: the three real webcam clips (moved to the real arm milestone, R1) and learning from a public recording
    of a real arm.
- **M1 (first demo), 2026-12-28, Complete on the simulated arm.**
  - Works: the arm learned itself in the program in 165 seconds with the right joint order. The
    learned skeleton (lines drawn for the parts) lay on the arm in both pictures. On 20 positions that the program had
    not seen, the tip error was 0.25% of reach with a cheap webcam (limit 5%). The safety checks, the Stop button and
    the check that no machine is named pass.
  - The window is a page in the web browser, served by the program, not a desktop app
    window.
- **M2 (accurate learning), 2026-12-28, PARTIAL.**
  - Works: learning the structure and axes, working with a cheap webcam, noticing a bumped camera and working with no
    network pass. In 16 runs, each with one cheap webcam and no typed setting, the program learned all six joints every
    time. Median axis error 0.22 degrees (limit 0.5). Median tip error 0.07% of reach and worst tip error 0.45%
    (limit 2%).
  - Still to do: the laptop speed check, Windows and Linux (the code compiles there except the add-on and program
    window parts, and nothing has run there) and the neural network point follower, which had not been downloaded.
- **M3 (limits, control and the full app), 2026-12-28, PARTIAL.**
  - Works: finding joint limits, not hitting itself, moving to targets, replacing and replaying add-ons, and one main
    action on each screen pass.
  - Still to do: the five-click first run, because its test needs a person who is new to the program.
    [Decision 0007](docs/decisions/0007-no-new-user-tests.md) removed that condition.
- **M3.1 (driving and teaching), 2026-12-28, PARTIAL.**
  - Works: on-screen controls, teaching by hand and each step of a motion sequence pass.
  - Still to do: the part of the sequence check that needs a person who is new to the program. Decision 0007 removed
    it.
- **M0, 2026-12-28, Complete.**
  - Works: arms with the real robot's shape and no marks, one cheap 720p webcam with no lens data, 24
    runs for each arm. Median axis error 0.34 degrees for the SO-101 arm and 0.9 for the CR10 arm
    with a gripper, a two-finger hand (limit 1.5). In six 30-second clips, 96.0 to 99.4% of the followed points stay on
    the right part (limit 95%). One camera was compared with two, and arms with stickers with bare
    ones. The point follower also ran on a public recording of a real SO-101 arm.
  - Still to do: learning the arm from that recording. It does not count for passing.
- **M1, 2026-12-28, note.** The demo used the arm with marks.
- **M1, 2026-12-29, passed again on the real robots' shapes.**
  - Works: the whole program ran on arms with the real robot's shape and no marks, with two cheap
    webcams (directions 20 and 80 degrees, height 25 degrees, 2 arm lengths away). It started with no
    description of the arm. For the SO-101 and the CR10 with a gripper, it learned all six joints in the
    right order, and the learned skeleton lies on the arm in both pictures
    ([pictures](docs/evidence/m1-true-shapes/)). In six clicks for each arm, the tip really arrived within 0.2%
    and 0.8% of reach of the clicked place (limit 5%). A move before the user confirmed that the area
    is clear was refused.
  - The fast stop is tested in the safety process, which did not change.
- **M2, 2026-12-28, Linux.**
  - Works: all tests pass on Ubuntu 24.04, learning included.
  - Still to do: run on Windows.
- **M2, 2026-12-29, PARTIAL.**
  - Works: on the real robots' shapes with no marks, the program passed its
    [second final test](docs/trials/scene-trial-exam-2.md). It used 20 new camera positions, with one webcam and with
    two. In 40 runs, no joint that it reported as learned was wrong by more than 5 degrees. With one
    webcam, the median axis error was 0.25 degrees (limit 0.5) and the median tip error 0.28% of
    reach (limit 2%). It learned all six joints in 8 of 10 runs from recommended camera positions.
    One webcam is the minimum. The numbers of 2026-12-28 came from an arm with
    marks.
  - Does not work yet: Windows, because the neural point follower has not run there
    ([Windows check](docs/evidence/p4-windows.md)). Laptop speed, because the median learning time in busy
    surroundings is about 15 minutes, and single runs take up to 26 minutes (limit 15).
- **M2, 2026-12-30, PARTIAL.**
  - The [third final test](docs/trials/scene-trial-exam-3.md) used 30 new camera positions and three new backgrounds. One
    webcam did not pass: all six joints in 15 of 20 runs with 1920 x 1080 pixels and in 13 of 20 with 1280 x 720 pixels
    (limit 16). Two webcams learned all six joints in 18 of 20 runs. No joint was wrong. The median tip
    error with one large webcam was 0.24% of reach.
  - The causes were corrected, and the [fourth final test](docs/trials/scene-trial-exam-4.md) had 30 new positions and three new
    backgrounds. With pictures of 1920 x 1080 pixels it passed: 18 of 20 runs at recommended positions learned all six
    joints, with one webcam and with two, and no joint was wrong. The median tip error with one webcam was 0.17% of reach.
  - With one webcam of 1280 x 720 pixels it did not pass: 13 of 20 runs, and one joint was wrong by 5.9 degrees, at a
    random position far away.
  - Learning took 10 minutes in a typical run with one large webcam, and up to 34 (limit 15).
- **M3, 2026-12-29, Complete.**
  - Works: all its requirements pass on the real robots' shapes, with what the program learned
    ([using a learned arm](docs/evidence/m3-true-shapes.md), [add-ons and window](docs/evidence/m3-m4-acceptance.md)).
  - Limit: on the CR10 the program learned no end of any joint, because its stops are beyond half a
    turn.
- **M3.1, 2026-12-29, Complete.**
  - Works: on-screen controls, motion sequences and teaching by hand pass on the same two arms. The worst step of a
    sequence missed by 0.86% of reach, and the worst replay of a motion shown by hand by 1.90% (limit 2%).
- **M4 (a different machine), 2026-12-29, PARTIAL.**
  - Works: a better camera result, no graphics card, a second motor family and one-command add-ons pass. Arms of three
    shapes are learned with no change to the core code.
  - Does not work: a small simulated machine with sliding parts. The program finds its motors, outputs and
    inputs, but learned none of its moving parts from pictures. It reports them as not learned
    ([sliding parts](docs/evidence/m4-sliding-parts.md)). From exact point positions, it does find slides and shared
    motors.
- **M5 (closed ring of four bars), 2026-12-29, PARTIAL.**
  - Works: every four-bar ring for which the program gives an answer has its joints without a motor within
    0.44 degrees (limit 2).
  - Does not work yet: it gives an answer for 13 of 30 recordings and says it is not sure for the others,
    so the requirement does not hold for every ring ([four-bar rings](docs/evidence/m5-four-bar.md)).
- **M6 (robot hand), 2026-12-29, PARTIAL.**
  - Works: a hand with sixteen motors and two cheap webcams. In three finished runs the program learned 14,
    11 and 0 joints, and no answer was wrong. In the best run, three of four fingertips were right within
    2.71 mm (limit 5).
  - Still to do: a reliable result, all four fingertips within the limit (the second run had errors of up to
    17.21 mm), and a shorter run than 69 to 94 minutes ([robot hand](docs/evidence/m6-hand.md)).

- **M2 (accurate learning), 2026-12-30, PARTIAL.**
  - The network that follows points now works on several pictures side by side. This makes learning 7 to 10% faster, with the
    same result.
  - Does not work yet: on a server with a slower processor, the ten recommended positions took 26 minutes (median) and at most
    36 (limit 15). All six joints were learned in 7 of these 10 runs, and no joint was wrong.
- **M5 (closed ring of four bars), 2026-12-30, PARTIAL.**
  - Works: in the [final test](docs/trials/four-bar-test.md) with 20 new rings, all 22 answers were right. The joints without a
    motor were at most 0.78 degrees wrong (limit 2). None of 10 look-alikes without a ring was taken for a ring.
  - Does not work yet: at recommended camera positions the program gave an answer in 7 of 10 runs with one webcam and in 5
    of 10 with two (limit 8).
- **M2 (accurate learning), 2026-12-31, PARTIAL.**
  - The [sixth final test](docs/trials/scene-trial-exam-6.md) had 30 new camera positions in front of 15 busy
    backgrounds. Two webcams passed: all six joints in 20 of 20 runs at recommended positions, no wrong joint in 30 runs,
    and a median tip error of 0.12% of reach.
  - One webcam did not pass. With 1920 x 1080 pixels it learned all six joints in 16 of 20 runs, but one joint was wrong
    by 16 degrees, at a random position. With 1280 x 720 pixels it was 11 of 20 (limit 16).
  - Learning took 17 minutes in a typical run with two webcams, and up to 43 (limit 15).
  - Works on Windows: the program builds there, all tests pass, and it learned an arm with the neural
    network ([Windows check](docs/evidence/p4-windows.md)).
- **M4 (a different machine), 2026-12-31, PARTIAL.**
  - Works: an arm on a rail. The program learned the slide in all [eight runs](docs/evidence/m4-arm-on-a-rail.md). In one
    of them another joint was wrong by 8.5 degrees.
  - Does not work: small sliding parts, as before.
- **M5 (closed ring of four bars), 2026-12-31, PARTIAL, paused.** Known deficiency: the program gives no answer for about half
  of the rings (18 of 40 runs in the last test). Work on it is paused, and the milestones after it go on without it.
- **M6 (robot hand), 2026-12-30, PARTIAL.**
  - A fourth run learned 12 joints with no wrong answer. Three fingertips were found, with a median error of 10.68 mm and
    a worst error of 27.43 mm (limit 5).
- **M6 (robot hand), 2026-12-31, PARTIAL.**
  - Three tests with ten new camera positions each. In the [third](docs/trials/hand-test-3.md), 7 of 10 runs met every
    limit: at least 12 joints, and each fingertip that was found right within 5 mm (in one of the 7, three of four were found). No joint was wrong in any of the ten runs.
  - Does not work yet: one run learned nothing, one did not end within four hours, and one had a fingertip error of 8.49 mm.
    The [first](docs/trials/hand-test.md) and the [second test](docs/trials/hand-test-2.md) also had wrong joints. The
    causes found for these are corrected.
  - Drivers for real motors over USB and for real webcams are written. They were tested only with simulated devices.
- **M6 (robot hand), 2026-12-31, Complete.** Accepted in simulation
  ([decision 0006](docs/decisions/0006-phases-close-in-simulation.md)).
  - The [fourth test](docs/trials/hand-test-4.md) passed. In all 10 runs, with two webcams, the program learned 12 to 16 of the 16
    joints, no joint was wrong, and each fingertip that it found was right within 3.42 mm (limit 5).
  - What was new: the program holds the lens at a usual value until both webcams are joined. Each webcam can lead the calculation.
    A new check looks at the poses in which two neighboring joints both moved.
  - Not solved: in 3 runs, one of the four fingertips was not found. A run took 41 to 105 minutes.
- **After M6, 2026-12-31.** Work on other milestones, without a change of their status:
  - M2: two different webcams learned the whole arm in [14 of 16 runs](docs/trials/two-different-webcams.md). A 4K webcam
    [hardly helps](docs/trials/large-picture-test.md).
  - M4: for motors that only count their steps, the program checks the start position after power-on, and looks for lost steps now and then
    while driving ([method](docs/methods/lost-steps.md)). Tested in simulation only.

## Notes

- If the calculation misses its target in simulation, the
  fallback is printed markers (tags) on the machine.
- All milestones before the real arm are developed and tested on a simulated arm and simulated cameras
  ([decision 0001](docs/decisions/0001-simulation-first.md)). The real arm milestone repeats the checks on a real arm.
- The different machine, four-bar ring and robot hand milestones follow driving and teaching
  ([decision 0009](docs/decisions/0009-any-machine-without-a-type.md)). Everything after the robot hand
  is a direction, not a promise.
- The milestones name test machines, not modes of the program. The program has no list of machine types.
- Object handling (M8) needs a different machine (M4) but not the ring or hand milestones. Learning and control of
  arms come first.
- A legged robot on a stand (M10) is learned like a hand: several chains on one fixed body. The legs hide each other, so
  the test compares two, three and four webcams. The calculation takes any number, but no test has used more than two.
- Standing and walking (M10) need new parts: the place and tilt of a body that moves freely, which feet touch the floor,
  balance, steps, and a faster control loop. Webcams are too slow for balance, so the program reads the tilt sensor that
  the robot already has.
- Learning by watching (M9) needs object handling, not the work on hands. The program learns the goal of the task, so
  any gripper that can hold the objects is enough.
