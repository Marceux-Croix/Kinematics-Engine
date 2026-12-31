# Self-learning kinematics engine: design

## Summary

This program learns how a machine that it has never seen is built, such as a small robot arm, and then moves it for you.
It turns the motors carefully, watches with any webcam, and works out the parts and how far each one can move (the
machine's **kinematics**). It starts with small robot arms and is designed to grow to **linkages** (parts joined in closed
rings, like a folding ladder) and hands.

- A **link** is one rigid part of a machine, like your forearm.
- A **joint** is a place where two parts move against each other, like an elbow.
- An **axis** is the line that a joint turns about, like the pin of a door hinge.

Six decisions shape the design:

1. **You do not set up the camera.** The program calculates the lens and camera position together with the machine.
2. **It measures while the machine is still.** It moves, stops, waits, then looks. This removes most webcam problems,
   such as blur and delay.
3. **The machine is stored as parts and joints.** This allows closed rings, joints with no motor, and one motor that
   drives several joints.
4. **One small safety process controls the motors.** Everything else, add-ons (plugins) included, can only ask for motion.
5. **It is written in Rust.** Vision models are ONNX files (a format for trained models), plugins are WebAssembly (code
   that runs in a closed box), and the app window uses web technology. Python is allowed only in optional separate
   programs.
6. **Existing free software comes first.** New code goes into the learning steps that join it.

Physics sets two limits:

- **Webcams alone cannot tell size, even two of them.** A small arm nearby looks like a large arm far away. To give
  millimeters, the program needs one known length. It finds the shape, the axes and the angles without one.
- **"Any arm" means any arm with a driver.** A driver is a small piece of software that talks to one family of motors.

The accuracy and speed figures on this page are targets. The program has run only on simulated machines, never on a real
one. Arms work (all 20 runs with two webcams of 1920 x 1080 pixels in recommended positions, 16 of 20 with one), four-bar linkages (a closed ring of four bars) worked
in 22 of 40 runs, a hand passed its last test (at least 12 of 16 joints in all 10 runs), and small sliding parts do not work. [Results](guide/results.md) gives the
measurements.

## Uses

The program is meant to give a correct model to a machine that lacks one. A **model** is a description of the parts, joints and
limits that software can use.

- **An arm that differs from its drawings:** its model matches the arm as assembled.
- **A 3D-printed or repaired arm:** correct its model in minutes, without measuring by hand.
- **A homemade arm:** control it without writing its mathematics.

## Scope

The program produces a checked model of the machine and drives the machine with it. The model lists the links, the
joints, which motor drives which joint, how far each joint can move, and how uncertain each value is.

You can then move the machine with on-screen controls or with saved steps that you build or show by hand. Later, the
webcams find objects so that the arm can pick them up and stack them. Last, the arm learns a task by watching a person.

Kinds of machine are added one at a time, because each adds one new difficulty. Each row is one kind.

| Kind of machine | Example | New difficulty |
| --- | --- | --- |
| A. Arm with joints in one chain | Desktop arm with 6 joints | The starting case |
| B. Several branches, one motor per joint | Hand with a motor on every joint | Small parts hide each other, and the machine can hit itself |
| C. Parts joined in a closed ring (linkage) | Four bars in a ring, driven by one motor | Joints with no motor, and the ring must stay closed |
| D. Fewer motors than joints, or joints tied together | Hand moved by cords (tendons) | The position depends on what the machine touches, not only on the motors |

Kind C is built before kind B: a ring of four bars with one motor is cheaper to test than a hand, and fingers contain
such rings too.

**Out of scope**

- Certified safety of the kind that regulations require for machines near people.
- Searching for the end stops (where a joint cannot go farther) of industrial arms. The design lets the program watch
  such an arm while the arm's own controller moves it. Not built yet.
- Measurement at the accuracy of a measuring laboratory. Laser trackers already do that.

## Requirements

A requirement is something the finished program must do, with a test that says whether it does. The program is built in
stages called **milestones**. The column "Stage that proves it" names the milestone; [Testing and
milestones](#testing-and-milestones) describes each one.

In these tables, the arm's length means its length when stretched out, and **median error** means that half of the
errors are smaller. Each row is one requirement. The code in the first column is its short name.

### Learning

| Code | Requirement | Passes when | Stage that proves it |
| --- | --- | --- | --- |
| L1 | Find the motors | It lists every motor on a supported motor cable, and you type no ID numbers | M2, accurate learning |
| L2 | Find the structure | The order of the parts and the joint types are correct, with no hint from you | M2, accurate learning |
| L3 | Match motors to joints | Each motor has the correct joint, direction, gear ratio and zero position | M2, accurate learning |
| L4 | Find joint axes with a basic webcam | Median axis error ≤ 0.5° | M2, accurate learning |
| L5 | Predict the position of the arm's tip with a basic webcam | Median error ≤ 2% of the arm's length, once you give one known length | M2, accurate learning |
| L6 | Find how far each joint can move | Within 3° of the true end stop, never forced past it | M3, limits and control |
| L7 | Do not hit itself | No contact in 500 random moves after learning | M3, limits and control |
| L8 | Learn closed linkages | Predicts the joints with no motor of a four-bar ring within 2° | M5, four-bar linkage |
| L9 | Say what it does not know | Marks any joint it cannot see well as not learned, and gives the reason | M2, accurate learning |

The two accuracy limits on the axes (0.5°) and on the tip (2%) belong together. On a 400 mm arm, an error of 0.5° at the
base joint moves the tip about 3.5 mm. That leaves room for the errors of the other joints inside the 8 mm that 2%
allows.

### Webcam

| Code | Requirement | Passes when | Stage that proves it |
| --- | --- | --- | --- |
| C1 | No camera setup step | No printed pattern, lens file, camera model or measured position | M0, can it work at all |
| C2 | Works with a cheap webcam | Meets L4 and L5 with a 720p picture, 15 pictures per second, with autofocus | M2, accurate learning |
| C3 | Better camera, better result | The program works the same way; the error falls with a sharper picture or a second camera | M4, a different machine |
| C4 | Notice a bumped camera | Detects the move, calculates the new camera position, keeps earlier data | M2, accurate learning |

### Computer and machine

| Code | Requirement | Passes when | Stage that proves it |
| --- | --- | --- | --- |
| P1 | Runs on an everyday laptop | Meets all performance targets on an ordinary laptop, estimated from timed runs ([decision 0008](decisions/0008-laptop-speed-is-estimated.md)) | M2, accurate learning |
| P2 | Works offline | No network needed after install | M2, accurate learning |
| P3 | No need for NVIDIA graphics hardware | Same results on Apple, AMD, Intel and NVIDIA graphics | M4, a different machine |
| P4 | Any desktop system | Builds, passes its tests and learns an arm on macOS, Windows and Linux | M2, accurate learning |
| P5 | Any machine | The main program contains no machine name, type, part size or joint count. You never select or describe the machine. Only the driver plugin knows the motor family ([decision 0009](decisions/0009-any-machine-without-a-type.md)) | M1, first demo |

### Add-ons

| Code | Requirement | Passes when | Stage that proves it |
| --- | --- | --- | --- |
| E1 | New features need no changes to the main program | A second motor family is added with zero changes to the main program (the core) | M4, a different machine |
| E2 | Hot swap | Replace a running plugin in ≤ 2 s with no lost data from the session | M3, limits and control |
| E3 | Plugins are easy to write | One command makes a running plugin from a template, with a test and sample data ([decision 0009](decisions/0009-any-machine-without-a-type.md)) | M4, a different machine |
| E4 | Bad plugins are contained | A plugin that crashes or loops forever never stops the main program or moves a motor | M3, limits and control |
| E5 | Repeatable | Any recorded session can be played again through any plugin version | M3, limits and control |

### Safe movement

| Code | Requirement | Passes when | Stage that proves it |
| --- | --- | --- | --- |
| S1 | One path to the motors | Only the safety process can open the connection to the motors (the motor bus) | M1, first demo |
| S2 | Fast stop | An overload, or a motor that stops reporting, triggers a stop in ≤ 100 ms | M1, first demo |
| S3 | Safe default | No motion until a person confirms that the area is clear and that a power switch or plug is in reach | M1, first demo |

### Control and window

| Code | Requirement | Passes when | Stage that proves it |
| --- | --- | --- | --- |
| K1 | Move to a target | The tip arrives within 2% of the arm's length, or 1% after a correction that uses the camera | M3, limits and control |
| K2 | Plan a path around itself and around marked obstacles | No contact in 500 random targets; says so when no path exists | M3, limits and control |
| K3 | Move smoothly | Speed, acceleration and jerk (how fast the acceleration changes) stay within limits | M3, limits and control |
| K4 | Move by on-screen controls | Each joint and the tip can be moved from the screen; motion stops when you release the control | M3.1, driving and teaching |
| K5 | Program motion sequences | A 5-step sequence can be built, saved, edited and repeated in the window; each step meets K1 | M3.1, driving and teaching |
| K6 | Teach by showing | A person guides the arm by hand; when the arm repeats the motion, the tip follows the recorded path within 2% of the arm's length | M3.1, driving and teaching |
| U1 | Simple first run | From plugging in to a learned arm in ≤ 5 clicks | M3, limits and control |
| U2 | One main action per screen | Every other control is hidden until you ask for it | M3, limits and control |
| U3 | Always possible to stop | The Stop button and the space bar work on every screen | M1, first demo |

### Objects around the arm

Work on these has not started. Blocks are only the first test, because they are easy to measure.

| Code | Requirement | Passes when | Stage that proves it |
| --- | --- | --- | --- |
| V1 | Find objects | Finds every visible object in a mixed set of everyday items on a table, with position error ≤ 2% of the arm's length | M8, objects |
| V2 | Pick and place | Stacks three blocks in at least 8 of 10 attempts, and sorts a mixed set of items that it can grip in at least 8 of 10 | M8, objects |
| V3 | Avoid what it sees | No contact in 100 moves with any found object except the one it handles | M8, objects |
| V4 | Learn by watching | After watching a person once, repeats each of three different tasks with its own gripper in at least 7 of 10 attempts: one task stacks, one sorts or arranges, one follows a path such as wiping | M9, learning by watching |
| V5 | Show what it understood | Lists the steps it saw and marks any that it is not sure of; nothing moves until you accept them | M9, learning by watching |

## Camera

You point one or two webcams at the machine and start. Two are recommended and one is the minimum. The program calculates
the lens and camera position from the machine's motion: a part that turns through known angles in front of a fixed camera
gives the same geometry as a camera that moves around a fixed object.

### What the camera can and cannot recover

Each row is one thing the program needs to know.

| What the program needs | Can one webcam give it? | If the result is weak |
| --- | --- | --- |
| Zoom of the lens (focal length) and how it bends the picture (distortion) | Yes, after joints with axes in different directions have moved | Start from several guesses of the lens, keep the best, and treat a doubted value as less certain |
| Camera position | Yes, relative to the machine | Notice a moved camera. You press Look again, and the program calculates the new position |
| Joint axes and angles | Yes | Ask for a second view |
| Lengths of the parts compared with each other | Yes | Ask for a second view |
| Size in millimeters | **No** | Ask for one known length |
| Which part is nearer, in a flat-looking view | Sometimes unclear | Keep both answers until a move tells them apart |

For millimeters, you measure the distance between the axes of two neighboring joints with a ruler and type it in, at any
time after learning. Until then, the program works in proportions. Not built yet: the size from a smart motor (one that
reports its model, which has a published case size), from a printed sticker of known size, or from a bank card held in
view (standard width 85.6 mm). A motor cannot help when it is hidden inside the arm.

### How a poor webcam becomes good enough

1. **Stop and look.** The program measures only after the picture has been still for several pictures, so motion blur,
   picture skew from the sensor (rolling shutter) and USB delay do not matter.
2. **Average** 4 still pictures for each position.
3. **Track roughly, then refine.** A **neural network** (a program trained on examples) follows points in a 512 × 384
   picture, where one pixel covers 2.5 pixels of a 1280-wide picture and 3.75 of a 1920-wide one. An older method then sharpens each position at full
   resolution.
4. **Reject bad points** that slip or land on the background.
5. **Remove small picture changes.** Each camera gets one lens value for the whole run. The program measures autofocus
   changes on the still background and removes them. It locks focus, exposure and white balance of a real webcam where
   the webcam allows it. Not built yet: a separate focal length for each position.

At 1280 pixels wide with a lens that sees 60°, one pixel covers about 0.7 mm at 0.8 m. That makes the tip limit of 2%
(8 mm on a 400 mm arm) plausible. It does not prove it. Larger pictures help: with 1920 x 1080 pixels, and with
a second search for each point, the error of the last joint was about half of that with 1280 x 720 pixels
([measurements](trials/scene-trial-findings.md#larger-pictures)).

The point follower is LocoTrack, "base" size ([decision 0010](decisions/0010-locotrack-follows-the-points.md)). In a test
on simulated video it kept 89% of the visible points in the right place, the method without a neural network 64%, and
AllTracker 83 to 85% while taking four to six times as long. TAPNext++ was not tested. The test used a machine the size of
a laptop (4 processors, 16 GB, no graphics card), and all trackers got the same pictures and points
([tracker comparison](trials/tracker-comparison.md)).

### Two cameras

A second camera sees parts that the first cannot, and measures motion toward and away from the first. It is recommended
for arms and expected for hands. Both cameras watch the same joints move, so the program calculates both positions with no
measuring. The cameras need not match or take pictures at the same instant. Put them about 60 to 90° apart around the
machine. Not built yet: a warning when they are too close together. All cameras look at the same time, so two cameras
halve the looking time. Where they share a USB hub that cannot carry both, the camera software takes pictures in turn.

### Stickers

No stickers is the goal and the default. Before it asks for one, the program uses surface detail (screws, seams, labels,
cables, 3D-print lines), the moving outline (no help for a round part spinning in place), attached parts such as a
gripper, and the motors (a motor that turned with nothing visibly moving gets a note). If all fail, the app asks for one
mark on one named part.

A printed sheet of stickers helps with plain parts:

- Use unique square code patterns such as AprilTags, not identical dots, which are easily confused.
- Put one or more on each part, facing the cameras, never across a joint. The exact spot does not matter.
- Tape or marker scribbles also help tracking, but give no size.
- Not built yet: the size from stickers. Tags about 40 mm wide would suit a desktop arm. Check one with a ruler, because
  printers often shrink or enlarge pages.

The program will struggle with bare, shiny or symmetrical parts (it names the part and suggests a sticker), with all axes
along the camera's line of view (it can hardly work out the lens and asks you to move the camera to the side), and with
hidden parts (a second webcam helps).

## Architecture

The program runs as two separate running programs (**processes**): a main program that learns and plans, and a small
safety process that moves the motors. If the main program or a plugin crashes, the safety process still holds or stops
the machine.

![The window, the command line and helper plugins send commands to the main program, called the workbench. The workbench sends motor commands to the safety process, and only the safety process reaches motors, pumps, heaters and sensors. Camera pictures go to the workbench.](images/architecture.svg)

*Only the safety process can move the motors.*

- **The session log is only added to, never edited.** It stores pictures, commands, motor reports and results with their
  times. Any session can be played again to test a new method without the hardware.
- **The parts of the program talk through messages of fixed types.** They never call each other directly. That makes
  each part replaceable.
- **Built-in parts use the same connection points (interfaces) as plugins.** If our own calculation needs a private
  shortcut, the interface is wrong and gets fixed.
- **Scripts can do anything the app does.** The app, the command line and other programs use the same commands.

## Mechanism model

The program stores the machine as links and the joints that connect them. A simple arm is a chain, a ring of four bars is
a closed loop, and neither needs special code. Each row is one kind of stored item.

| Item | What the program stores for it |
| --- | --- |
| Link | Points followed on it, and a simplified shape for collision checks |
| Joint | Type (turning, sliding, fixed), axis, range, with or without a motor |
| Loop (closed ring) | Which two parts must meet, and how |
| Motor or other drive | Its address, what it reports, its force and speed limits |
| Actuation map | How motor positions produce joint positions |
| Camera | Lens, position, size scale if known |

Every learned value carries its uncertainty and one of three states: unknown (not learned), estimated or verified
(checked).

The **actuation map** makes hands possible later. It is a table of numbers: each joint position is the sum of the motors
that drive it, each with a direction and a gear ratio, plus a fixed starting value. A plugin can later supply a more
complex rule. A motor can carry a note that says what has not been learned about it.

- Motors that move the same joints in a fixed proportion cannot be told apart, so the program moves them together as one
  **drive**. Targets, paths, tip moves and the end-stop search use drives.
- Limits on speed, acceleration and jerk, and the test for "arrived", are measured in motor turn. A slide that moves
  10 mm for each radian (57°) of motor turn therefore moves slowly in millimeters.
- If the motors cannot make a requested position, the program takes the nearest one they can make. A motor that moves no
  joint gets no commands.

The model is saved as JSON (a common text format) with a version number. The program can also write URDF, a common robot
file, as output only, because URDF cannot describe closed rings. For closed rings, or motors that move more than one
joint, it writes MJCF, the file format of the MuJoCo simulator.

## Learning pipeline

The program learns a machine in six steps and a check. Steps 4 and 5 repeat until more motion stops helping.

1. **Discover.** Search the motor cable. Record each motor's type, what it reports and its built-in limits.
2. **Wiggle.** Move one motor at a time, in two steps of 5.2° to each side, and back. Then turn each motor alone by 26° to
   each side, and record which points move.
3. **Find the structure.** A point on the forearm moves for the base, shoulder and elbow motors, so its list of motors
   includes the list for the upper arm. Sorting parts by these lists gives their order. If other motors sag or move at the
   same time, their effect is first separated out ([detail](methods/finding-the-structure.md)).
4. **Calculate** the camera, joints, motor map and point positions together ([detail](methods/calculation.md)).
5. **Choose the next position.** Try 16 random positions with each motor within 26° of its start, and pick the one that is
   expected to reduce uncertainty most. When two structures explain the data about equally well, pick the position where
   they differ most. These positions are not checked for contact. Not built yet: choosing only from space known to be safe
   ([detail](methods/next-move.md)).
6. **Find the end stops.** Turn each joint slowly with low force until something holds it, push once a little harder, and
   back off. Look again with neighboring joints elsewhere. An end counts only when both looks agree. Keep a margin of 2°
   ([detail](methods/joint-ends.md)).
7. **Check.** Move to 20 unused positions and compare where the arm was predicted to be with where the camera saw it. Not
   built yet in the program: only the tests make this comparison.

### Machines with branches

A hand has several fingers on one palm. To keep learning short and right:

- Every finger turns a pair of its joints in the same move. For 16 joints on four fingers this took 92 to 115 looks in
  three runs, in place of 345.
- When the order of joints changes, only the parts that moved are calculated again.
- Two cameras must agree on each finger, because from one camera a finger can look like its mirror image. No joint of a
  finger counts as learned while the cameras disagree.

### Passive joints and closed rings

A **passive joint** has no motor. When points respond to one motor but move as separate parts, either gears turn each part
or the parts form a closed ring. The program finds the **crank** (the part the motor turns), then the other parts, then the
**pins** (points that two parts share). It calculates the ring and the gear answers, and keeps the one with the clearly
smaller error. If neither wins clearly, it keeps both and says so. It does not learn an answer it cannot support, for
example after a motor turned less than 40° ([detail and limits](methods/loops-and-gears.md)).

A ring needs larger turns than the usual 26°: up to 69° to each side, or 138° for a motor that hardly moves its part in
the pictures. The program goes step by step and turns back when something holds a motor. When a ring and a branch both
explain what was seen, it moves to where their predictions differ most
([Bongard, Zykov and Lipson, 2006](https://static.ias.edu/pitp/archive/2012files/Resilient_Machines%28Science06%29.pdf)).
If no position tells them apart, it says that it cannot tell. With two webcams, each first learns the ring alone, then
both sets of points are calculated together.
[Sturm's articulation package](https://github.com/tum-vision/articulation) was the reference. It needs the full position
and tilt of each part and an old version of the robot software ROS, so ours works from followed points.

### What each motor does

The program does not assume that a motor turns one joint. A motor that moves nothing the camera sees gets no joint.
Motors that always move together count as one drive, and their shares stay unlearned. Motors that move the same points
along the same paths drive one joint. A motor that moves several parts may get two joints. Each unclear case leaves a note
on the motor. When the axes or the lens are in doubt (for example, the zoom of the lens is uncertain by more than 15%),
nothing is counted as learned ([detail](methods/finding-the-structure.md), [checks](methods/checks.md)).

### Turning or sliding

The program is designed to decide from the pictures whether a joint turns or slides, so that you never say so. In
simulation, a large slide (a rail under an arm) was learned, and small sliding parts do not work yet. A sliding part's points move on
straight lines, so a joint with bent paths can only turn. For the others it calculates both and needs a clear winner.
Otherwise the joint's type and axis are "unknown", and so are those it carries. A machine where every joint slides has no
learned axes, because many lenses explain the same pictures ([detail](methods/slides.md)). The idea of one motion that
covers both kinds is from [MoMa-SG](https://arxiv.org/abs/2602.16356) ([code](https://github.com/robot-learning-freiburg/MoMa-SG),
MIT). We write our own, because theirs needs a camera that measures distance.

### The fit

This finds the camera, joint axes, motor map and point positions that best explain every picture and keep every ring
closed:

```latex
\min_{K,\,\xi,\,P}\; \sum_{k,i} \rho\!\left( \left\| z_{ik} - \pi\!\left(K,\; T_{\ell(i)}(q_k;\,\xi)\, P_i\right) \right\|^2 \right) + \sum_{k,\,\text{loops}} \left\| \log\!\left(T_a(q_k)^{-1}\, T_b(q_k)\right) \right\|^2_{\Omega}, \qquad q_k = g(a_k)
```

- K is the camera, ξ the joint axes, P the positions of points on the parts.
- z is where the camera saw point i in machine position k.
- π says where a point should appear, and T moves it with the joints of its link ℓ.
- ρ limits the pull of badly followed points.
- q are joint angles, which follow from motor positions a through the actuation map g.
- T_a and T_b are the two sides of a closed ring, and Ω says how strongly they must meet.

In words: make predicted points land where the camera saw them, and keep every ring closed. A poor first guess can give a
wrong answer, so the program starts from several zoom values and both near-far orders and keeps the best.

### Motors with less feedback

Each row is one kind of motor.

| What the motor reports | What still works |
| --- | --- |
| Position and electric current | Everything |
| Position only | Everything except the automatic search for end stops. The limits are then the farthest positions that were reached |
| Only a count of its steps (open-loop stepper) | Everything except the search for end stops. The pictures show lost steps ([detail](methods/lost-steps.md)) |
| Nothing (basic hobby motor) | Not built yet |

## Control and motion planning

You give a target, and the program plans a path without contact, moves smoothly, then uses the camera to correct the
remaining error. It reads the learned model and has no code for one particular arm
([planning](methods/planning.md), [driving](methods/driving.md)).

1. **Find joint positions** that reach the target within the limits, starting from the present position, and take the first
   without contact.
2. **Plan the path.** Try the straight path first. If it collides, use RRT-Connect (a standard random search from both
   ends), then shorten the result.
3. **Set the timing** so that speed, acceleration and jerk (how fast acceleration changes) stay within limits.
4. **Move.** Send positions to the motors 50 times a second. Each motor's own controller does the fine control.
5. **Correct.** Stop, look, and make a small correction, up to three times.

The correction finds the small change of the joints that best removes the error the camera sees:

```latex
\min_{\Delta q}\; \left\| J(q)\,\Delta q - e \right\|^2 + \lambda^2 \left\| \Delta q \right\|^2 \quad \text{s.t.}\quad q_{\min} \le q + \Delta q \le q_{\max}
```

- Δq is the change of the joint positions q.
- J says how the tip moves with each joint.
- e is the measured error of the tip.
- λ keeps the motion small in awkward positions of the arm.
- q_min and q_max are the joint limits.

In words: cancel the error without a large movement and without leaving the limits.

The program corrects only after a move to a place you named, with the arm at rest, never during hand guiding or a held
control. It looks for learned points on the tip's part. With too few, it uses the neural tracker, but not on a computer
where one such look takes more than a second. With too few points that agree, it does nothing. It stops when a correction
does not help. Every correction goes through the planner and the safety process.

### On-screen controls and saved steps

These are part of the motion control milestone (M3.1).

- **Controls.** You move one joint, or the tip along a straight line, while you hold the control.
- **Sequences.** A list of steps: go to a saved position or tip target, open or close the gripper, wait, repeat.
- **Teaching by showing.** You guide the arm by hand while the program records motor positions, which become steps you can
  edit. This needs motors that report position and can be turned by hand. From scene scanning (M8), a step can be stored
  relative to a found object.
- **Checks.** The whole sequence is planned and previewed with a see-through arm first, and an impossible step is named
  with its reason. It is saved as a versioned JSON file that records its model, and checked again if the model changes.
- **Safety.** Every move goes through the planner and the safety process, and a person confirms that the area is clear
  before each run, repeating runs included.

### Scene scanning

At the scene scanning milestone (M8), the arm finds objects with the same webcams, with no new setup.

1. With the arm still, find the table and the objects, ignoring the arm.
2. Two webcams locate an object both can see. One webcam locates only objects on a table it has located.
3. Found objects become obstacles, and a held object moves with the arm in collision checks.
4. After each pick or place, look again, and stop or retry if the object is not where it should be.

Stacking needs the camera correction: on a 400 mm arm, 2% of its length is 8 mm, too loose for small blocks, and 1% is
4 mm.

### Learning by watching a person

At the learning-by-watching milestone (M9), you do a task in front of the webcams, and the arm does the same task. The arm holds still
while you work, and you stay out of its reach or the motors are off. The program records what happened to the objects
("the red block went on the blue block"), or for wiping or stirring the path of the tool you hold. It plans grips that suit
its own gripper, names any step it cannot do and why, and shows the result as a sequence you can correct before anything
moves. It runs the sequence with the scene scan, so objects can start in new places. Watching a moving hand needs live
video, which stays on your computer.

### Behavior that depends on what has been learned

- A planned move does not make the machine touch itself, go below the lowest place it reached while learning, enter a box
  you added, or turn a joint past its range. Unvisited space at the side is not blocked
  ([decision 0004](decisions/0004-unexplored-space-is-blocked.md)).
- Not built yet: slower motion and wider clearance when less certain.
- For closed rings, each planned position is adjusted until the ring closes.
- For hands, each fingertip is a target and all are calculated together. For soft hands or hands moved by cords, a plugin
  says how the tips move with each motor.

One webcam cannot reliably measure the distance of an unknown object. Until scene scanning (M8), the planner does not
promise to avoid a coffee mug in the way. After it, the planner still cannot avoid objects the cameras cannot see. A
plugin for a distance-measuring camera could improve that.

## Interface

The app is one window with the live video at its center. It draws the learned skeleton (lines for parts, dots for joints)
on the real arm, so you can see whether it is right without reading a number. While learning, it shows the present answer
as a draft in 3D and on the pictures, a line such as "Learning the elbow", the time left and a Stop button. Parts not yet
learned are half see-through. A wide or flat part is drawn as a shell, not a bar. Motor notes and other outputs and inputs
are named beside the picture. Each row is one screen.

| Screen | What you see | Main action |
| --- | --- | --- |
| Connect | Live video and the motors found | Start learning |
| Learn | The skeleton as it forms, one line of status, time left | Stop |
| Drive | A tip you can drag and a see-through copy of the planned move. From motion control (M3.1), joint and tip controls, closed until you open them | Drag the ball or click a picture |
| Sequence (from motion control, M3.1) | Saved steps and a see-through copy of the whole routine. Run is not highlighted | Add this position |
| Model | The finished model, its accuracy, anything uncertain | Export (save to a file) |

Design rules:

1. One main button per screen. Stop is the only control that never disappears.
2. Plain words, such as "I can't see the wrist. Move the camera left." No error codes or tables of numbers.
3. The video is the interface: click a joint to inspect it, drag the tip to move it, add a box on the Model screen to
   block an area.
4. A see-through arm shows each planned move first.
5. A neutral screen, one accent color for motion, red only for stop and faults.
6. Animation shows progress or motion and never decorates. Screen changes stay under 200 ms.
7. Charts, logs and calculation settings sit in one Advanced panel, closed by default.
8. No settings to start. The program chooses camera, port and motor type, and you can change them.

Plugins describe their controls as data (a slider, a switch, a list), and the app draws them in its own style.

## Safety

The main danger is moving a machine that the program does not yet understand. The safety process assumes that every
request may be wrong, and it checks each one against hard limits.

- **Start small.** First moves turn one motor, in two steps of 5.2° to each side, with the same torque (turning force)
  limit as other moves. Not built yet: the lowest force that moves the motor, and limits that widen only after success.
- **Limit every command.** Force, speed, step size and range are capped before a command reaches the motor driver. The
  limits are also written into the motor when it supports them.
- **Watch every cycle.** 50 times a second, compare the commanded motion with the measured motion. Two bad readings in a
  row cause a stop.
- **Treat silence as a fault.** The main program sends a regular "I am running" signal. If it is missing for 100 ms while
  a motor moves or another output is on, the machine stops and holds. A machine that stands still with all outputs at
  rest stays as it is.
- **Put every other output to rest.** Pumps, valves, heaters and lamps get values cut to their safe range. A stop, a lost
  main program and hand guiding put each one at its declared resting value. A sensor reading outside its safe range stops
  the machine.
- **Handle gravity.** Cutting power makes many arms fall. The normal stop holds the arm with its motors, and cutting the
  power is the last resort. The app asks you to check that nobody is near and that you can reach the power switch. Not
  built yet: a note to support the arm during the first run.
- **Watch heat and load.** A motor hotter than 60 °C, or a load above 70% of its rated torque, stops the machine. Not
  built yet: a pause for a long-lasting load.
- **Hand guiding is a separate mode.** It is the only mode in which a person touches the arm. You start it on purpose and
  support the arm, the motors go to low force, and the program sends no motion of its own. A replay starts only after you
  confirm again that the area is clear.

**The search for end stops does not run** for a motor that does not report its load (electric current). Not built yet:
marking a machine as large or powered from the wall socket, to switch the search off.

This is not certified safety. The program runs on an ordinary laptop with an ordinary operating system, which can freeze
for a moment. A physical power switch or plug in reach is required, and no one should be within reach of the machine
while it learns.

## Extensibility

A new feature is a **plugin**: a folder with one description file (the manifest) and one program. You put the
folder into the plugins folder and choose the plugin. After a change, you can swap it while the program runs.

The connection points between the parts of the program exist from the first demo. Loading and replacing plugins while the
program runs is part of the limits and control milestone (M3).

### Plugin types

Each row is one type of plugin. Driver, tracker, explorer and exporter are built. The other types are planned.

| Type | Job | Example |
| --- | --- | --- |
| Driver | Talk to a family of motors, other outputs and other inputs | Motors on a CAN cable (a common wiring standard), a block of valves |
| Camera | Supply pictures | Camera that measures distance, phone camera |
| Tracker | Follow points in the pictures | Printed-tag tracker |
| Estimator | Turn followed points into a model | Model of a hand moved by cords |
| Explorer | Choose the next move | Faster search for hands |
| Planner | Turn a target into a path | OMPL |
| Exporter | Write the model to a file | MuJoCo, a skeleton in the STEP drawing format |
| Scene | Find objects and surfaces in the pictures | Finder for objects on a table |
| Skill | Use the finished model | Pick and place, wear check |

### Two ways to run

- **WebAssembly, the default.** The plugin runs in a closed box (sandbox), works on any laptop and can be written in
  several programming languages. It cannot reach the graphics card directly.
- **Helper process, for heavy work.** A separate program in any language, including Python with a model that uses the
  graphics card. It gets the same commands as messages on the computer, and shares video through memory.

The commands that plugins use are defined once in WIT (the WebAssembly interface language), and the code for both ways is
made from that definition.

### Manifest

The manifest says what a plugin is and what it may do. This one declares a tracker with one slider:

```toml
name = "my-tracker"
version = "0.1.0"
type = "tracker"
api = "1"
run = "wasm"            # or "process"
permissions = ["frames"]

[controls.sensitivity]
kind = "slider"
min = 0
max = 1
default = 0.5
```

### Swapping and safety rules

To replace a running plugin, the program loads the new version beside the old one and checks the interface version, plays
a short recorded session through it (a crash or invalid output rejects it), switches between two moves while the machine
holds still, and keeps the old version for one session in case the new one fails. A new version rebuilds what it needs
from the session log. To swap a motor driver, the motors must be stopped.

- `arm new-plugin tracker my-tracker` creates a working plugin from a template, with a test and sample data. It also works
  for `exporter`, `explorer` and `driver`. The plugin is a Rust program built against this program's source folder, with
  no network.
- The plugin interface is fixed as version 1. [PLUGINS.md](PLUGINS.md) says what may be added and what never changes.
- A plugin gets only the permissions it lists, and none can command motors directly.
- Only the safety process calls a driver plugin, with values already limited. A faulty driver can still damage them, so you
  must approve every driver, sandboxed ones included.
- A driver that runs as a separate program puts its devices at rest when its input ends. A WebAssembly driver cannot reach
  hardware until the interface can send data to devices, so for now it can only simulate.

## Outside software

The program uses its own code for the simulator, the calculation, collision checks and motion timing
([decision 0005](decisions/0005-own-parts-first.md)). For other work it uses existing projects whose license allows free use,
such as MIT, BSD or Apache 2.0.

Each row is one outside project that the program uses.

| Project | License | What it gives us |
| --- | --- | --- |
| [LocoTrack](https://github.com/cvlab-kaist/locotrack) | Apache 2.0 | Follows points from one picture to the next |
| [ONNX Runtime](https://github.com/microsoft/onnxruntime) | MIT | Runs the point tracker |
| [ort](https://crates.io/crates/ort) | MIT or Apache 2.0 | Calls ONNX Runtime from Rust, on the processor |
| [serial2](https://crates.io/crates/serial2) | BSD 2-Clause or Apache 2.0 | Opens the USB serial ports of real motors on macOS, Windows and Linux |
| [Wasmtime](https://crates.io/crates/wasmtime) | Apache 2.0 with LLVM exception | The closed box that plugins run in (sandbox) |

### Real motors and webcams

- **Motors** have a part of their own (`crates/usb-motors`, see [Real motors](guide/real-motors.md)). It talks to four
  protocols with its own code, because each protocol must follow the same safety rules at the start, for each goal and
  at a stop.
- **Webcams** use the camera interface of each system directly (`crates/webcam`, see
  [Real webcams](guide/machines-and-cameras.md#real-webcams)). [nokhwa](https://crates.io/crates/nokhwa), the common
  camera library for Rust, could not lock the camera settings on every system and could wait without a limit.

## Technology choices

The main program is written in Rust, a programming language that suits a program that controls hardware, runs several
tasks at once and installs as one piece. Most of the needed libraries already exist in Rust. Each row below is one part
that is not Rust.

| Part | Choice | Why |
| --- | --- | --- |
| Vision models | ONNX files, run from Rust with the ort library | The models are trained in Python. Converting them removes Python from the install |
| App screen | TypeScript and Three.js (web programming tools), shown in the browser | Web tools make a polished screen far easier than Rust's own tools |
| Research plugins | Python as a helper process | New models appear in Python first |

### Main decisions

Each row is one decision and the option that was rejected.

| Decision | Chosen | Rejected, and why |
| --- | --- | --- |
| Plugin format | WebAssembly components | Rust shared libraries: their connection format changes between versions, and a crash takes down the program |
| Learning method | Geometry calculation with a neural network that follows points | One neural network that does everything: it needs training for each robot and gives no readable joints |
| Measurement | While the machine is still | Continuous video: sensitive to blur, delay and picture skew (rolling shutter) |
| Calculation | Our own code (`crates/estimator`) | The libraries apex-solver and Ceres. Our own code can use the structure of this problem, and it adds no outside dependency |

### Outside parts

- LocoTrack is published for PyTorch, a Python AI library. We converted it to ONNX ourselves
  (`models/locotrack/export.py`), and the program runs it on the processor. Without ONNX
  Runtime, the built-in engine rten runs the same network. The method without a network is used only when the model files are
  missing.
- The ort library is still a release candidate (not a final version). Only one package of the program (`neural`) uses it,
  so it can be replaced.
- [WASI 0.3](https://wasi.dev/releases), the newest version of the standard that WebAssembly programs use to reach the
  computer, is current. Most languages other than Rust still target 0.2. The first plugin interface uses no feature that
  only 0.3 has.

## Performance targets

The program runs on an ordinary laptop, because it measures from still pictures and nothing heavy has to keep up with
live video. An ordinary laptop means a Windows or Linux computer with a 6 GB graphics card and 16 GB of memory, or a basic
Apple Silicon Mac with 16 GB. All figures are targets, one per row.

| Measure | Target |
| --- | --- |
| Time to learn a 6-joint arm | ≤ 15 minutes |
| Following 256 points on live video | ≥ 10 pictures per second |
| Update the calculation after a new position | ≤ 2 s |
| Final calculation | ≤ 60 s |
| Plan a move | ≤ 500 ms typical |
| Graphics memory | ≤ 4 GB |
| System memory | ≤ 6 GB |
| Safety checks | 50 times a second |

The learning time allows about 120 positions at 4 seconds each, or 8 minutes, plus wiggling, the search for end stops and
the final check.

LocoTrack took 0.46 s for each picture with 260 points on 4 server processors without a graphics card. A learning run has
about 230 pictures, so tracking adds one to two minutes. The tracker runs only while the program learns the machine.

## Simulation first

All development and all milestone tests run on a simulated arm with simulated cameras. Milestones M0 to M9 pass or fail in
simulation. Real hardware comes after, as its own stage (R1) that repeats the checks on a real arm. Until then, read "arm"
and "webcam" on this page as simulated ones.

- Simulated and real hardware connect through one interface for motors and one for cameras, and must pass the same tests.
  The rest of the program cannot tell them apart. One option picks the motors and one each camera, so a real camera can
  watch simulated motors.
- The learning code never reads the simulator's true model, and the window never shows it, because the program must find
  the machine by itself ([standing rules](STANDING_RULES.md)). Only tests may use it.
- A workbench window shows the arm, each joint position and the simulated picture. You drag a joint to move the arm.

Gear slack, friction, cable drag, real lens faults and real light are only as good as their simulation, so the real-arm
stage can still find problems.

## Steps to the first demo

The first demo is an arm on a desk that wiggles itself, then shows its own skeleton over the live video. Each row is one
step and ends with something to look at.

| Step | What you can see | Needs |
| --- | --- | --- |
| 1. Learn from perfect data | A simulated arm beside its learned skeleton, with the error shown | Computer |
| 2. Learn from bad video | The same from blurry simulated video with an unknown lens | Computer |
| 3. Follow real objects | Points that stay on a desk lamp moved by hand, and on real arms in LeRobot recordings | Webcam |
| 4. Move safely | The app finds the motors and wiggles one joint at a time, and Stop works | Arm |
| **5. Demo** | **The arm learns itself and its skeleton appears over the live video** | Arm and webcam |
| 6. Click to move | Click a point in the video and the tip goes there, slowly | Same |

Steps 1 to 3 are the feasibility milestone (M0), and steps 4 to 6 the first demo milestone (M1). Step 3 can be done at any
time.

- The demo has the separate safety process with force and speed limits, the session log, and the connection points
  between the parts of the program.


## Testing and milestones

Everything is tested in simulation first. The program's own simulator generates random arms and rings of four bars
(`fourbar:<seed>`, with a look-alike `fourbar-open:<seed>` whose ring is open), and hands later, all with known answers.
A filter makes the video look like that of a bad webcam: blur, noise, compression, drifting focus and dropped pictures.

Real accuracy is measured against an arm with a published model, using positions that the program did not learn from.
Each milestone must pass before the next begins. Each row is one milestone; the codes in the last column are the
requirements listed under [Requirements](#requirements).

| Milestone | What gets built | Passes when |
| --- | --- | --- |
| M0. Feasibility (steps 1 to 3) | Learning with no camera setup on simulated arms, a point-following test on simulated or downloaded video, and a trial calculation on LeRobot recordings that does not count toward passing | Median axis error ≤ 1.5° on simulated 720p video with no lens data. Points stay on the right part in three 30-second clips of arms with the real robot's shape, simulated or downloaded ([decision 0006](decisions/0006-phases-close-in-simulation.md)). One camera is compared with two, and bare arms with stickered ones |
| M1. First demo (steps 4 to 6) | Safety process, session log, one real arm, plain window | Joint order is correct, the skeleton lines up with the arm by eye, and the tip reaches clicked targets within 5% of the arm's length. Safety (S1 to S3), the Stop button on every screen (U3) and no machine-specific code (P5) pass |
| M2. Accurate learning | Same arm, point follower converted to ONNX, no typed settings | Motor, structure and axis learning and saying what is not learned (L1 to L5, L9), cheap and bumped webcams (C2, C4), laptop, offline and three desktop systems (P1, P2, P4) pass |
| M3. Limits, control and full app | Search for end stops, collision checks, path planning, plugin hot swap, finished screens | End stops and no self-contact (L6, L7), moving to targets (K1 to K3), plugin replacement, containment and replay (E2, E4, E5) and simple screens (U1, U2) pass |
| M3.1. Motion control | On-screen controls for joints and tip, motion sequences, teaching by showing | On-screen controls, saved sequences and teaching by showing (K4 to K6) pass |
| M4. Second arm | Different motor family and shape | No changes to the main program. The motor and sensor interface takes any drive and any sensor that the machine has. Sliding joints, and motors that do not move exactly one joint each, are found from the data. Better camera gives better result (C3), no NVIDIA need (P3), and new motor family and easy plugins (E1, E3) pass |
| M5. Four-bar linkage | One motor, joints with no motor | Joints with no motor predicted within 2° (L8) |
| M6. Hand, one motor per joint | At least 12 joints, two webcams | Fingertip error ≤ 5 mm |
| M7. Hand moved by cords | Learned motor-to-joint behavior, contact | Research. Target set after M6 |
| M8. Scene scanning | Finding objects with the webcams, pick and place | Finding, stacking and avoiding objects (V1 to V3) pass |
| M9. Learn by watching | Following hand and objects, turning a watched task into a sequence | Repeating a watched task and showing the steps first (V4, V5) pass |
| M10. Legged robot | Four legs on one body: first held on a stand, then standing and walking | On the stand, every leg and joint is found, with nothing stated wrongly. Standing and walking are research |
| R1. Real arm | Real camera and motor connections behind the same interfaces | The M0 to M9 checks that apply pass again on a real arm, with no changes to the main program |

The feasibility milestone (M0) accepts 1.5° because that is enough for a convincing demo. The full 0.5° target applies at
accurate learning (M2). Everything after the robot hand milestone (M6) is a direction, not a commitment. Scene scanning
(M8) needs the second arm (M4) but not the hand work (M5 to M7), so it can start before the hands. Learning by watching
(M9) needs scene scanning but not the hand work.

If learning with no camera setup misses its target in simulation, a real webcam
will not do better. The fallback is printed tags, which cost you one sheet of paper.

## Risks

Each row is one thing that could go wrong.

| Risk | Effect | Response |
| --- | --- | --- |
| Point following slips on plain plastic parts | Wrong structure | Reject badly followed points, suggest stickers, a plugin that reads printed tags |
| Loose gears look like bending parts | Accuracy stops improving | Approach positions from both directions and include the slack in the model |
| Friction looks like an end stop | False limits | Compare with the load measured in the middle of the range, and retry from another position |
| Fingers hide each other | A hand cannot be learned from one view | Second webcam, and move one finger at a time |
| Two webcams far apart see different sides of an object | The object is matched wrongly or placed wrongly | Use the table surface as a check, and look again after each move |
| The plugin interface is wrong the first time | Every plugin must be reworked | The interface is declared fixed as version 1 after a second motor family proved it. A change now needs version 2 ([PLUGINS.md](PLUGINS.md)) |

## Sources

- [AutoURDF paper](https://arxiv.org/html/2412.05507v2) and [code](https://github.com/jl6017/autourdf)
- [Analytic Robot Self-Model](https://arxiv.org/pdf/2610.15558): finds joint axes from images, but needs a camera that is
  already set up and knowledge of how the parts connect
- [Teaching Robots to Build Simulations of Themselves](https://arxiv.org/pdf/2311.12151) (Hu, Lin and Lipson, 2025):
  learns shape, joint motion and motor control from short raw video, with no prior knowledge of the joints. The model is a
  neural network, not named joints and parts
- [Martinez-Cantin, Lopes and Montesano, 2009](https://isr.tecnico.ulisboa.pt/wp-content/uploads/2015/05/2117_workshop_RSS09.pdf):
  selects the next move that tells the most about an unknown arm
- [Neural Jacobian Fields paper](https://arxiv.org/html/2407.08722v2) and
  [code](https://github.com/sizhe-li/neural-jacobian-field) and
  [recordings](https://huggingface.co/datasets/sizhe-lester-li/neural-jacobian-field)
- [Sturm, Stachniss and Burgard, 2011](https://arxiv.org/pdf/1405.7705) and
  [code](https://github.com/tum-vision/articulation): learns how parts are joined, closed rings included
- [Bongard, Zykov and Lipson, 2006](https://static.ias.edu/pitp/archive/2012files/Resilient_Machines%28Science06%29.pdf):
  chooses the move on which competing body models disagree most
- [MoMa-SG paper](https://arxiv.org/abs/2602.16356) and [code](https://github.com/robot-learning-freiburg/MoMa-SG): one
  calculation that decides between turning and sliding
- [LocoTrack](https://github.com/cvlab-kaist/locotrack) and its
  [weights](https://huggingface.co/datasets/hamacojr/LocoTrack-pytorch-weights) (the trained model)
- [AllTracker](https://github.com/aharley/alltracker) and its [weights](https://huggingface.co/aharley/alltracker)
- [TAPNext results](https://tap-next.github.io/) and [model files](https://huggingface.co/google/tapnet)
- [CoTracker3 license and speed](https://huggingface.co/fastforks/cotracker)
- [PyRoki code](https://github.com/chungmin99/pyroki)
- Library licenses: crates.io and PyPI package records
- [Sturm et al., 2008](https://jsturm.de/publications/data/sturm08icra.pdf): learning a robot's structure from one camera
- [LeRobot](https://huggingface.co/lerobot) and its [SO-101 guide](https://huggingface.co/docs/lerobot/en/so101)
