# Kinematics Engine Architecture

## Overview

This page shows which parts the program is made of and how they talk to each other. It is for a
programmer who wants to read or change the code.

The program moves a machine that it knows nothing about, such as a robot arm, and watches it with an
ordinary webcam. Nobody tells it the lens or the position of the camera. From this it learns how the
machine is built and how far each part can move. So far it runs only on simulated machines.

[How it works](docs/guide/how-it-works.md) explains the method. The full design and the reasons for
it are in [`docs/DESIGN.md`](docs/DESIGN.md).

![The parts of the program and what they say to each other](docs/images/architecture.svg)

## Processes

The program runs as several separate running programs, called processes. If one of them fails, the
others go on. Each row is one of them.

| Process | Program name | Job |
|---|---|---|
| Workbench | `workbench` | Learns the machine, plans moves, serves the window and answers commands |
| Safety process | `safety-process` | The only code that opens the motors, outputs and inputs, or starts a driver plugin (an add-on that talks to one kind of motor). It limits speed, torque (turning force), range and step size, watches every reading, and stops on any fault |
| Window | a browser page from `ui/` | Shows the arm and the cameras, and sends commands |
| Command line | `arm` | Sends the same commands as the window |
| Helper plugins | any program | Add-ons that run only when you allow them by name |

## Crates

The code is split into packages, called crates in the Rust programming language, so that each job
has one place. A joint is a place where two parts of a machine move against each other, like an
elbow. A link is one rigid part between joints, like the forearm. Each row is one crate.

| Crate | What it does |
|---|---|
| `mechanism` | Holds the description of the machine: its links and joints, the camera model, the size of the arm and the JSON file. It also exports the description as URDF and MJCF (the format of the MuJoCo simulator), two file formats for robot software. `scripts/check_mjcf.py` checks the MuJoCo file in MuJoCo |
| `device` | Defines how the program talks to motors, cameras, outputs and inputs, and holds the checks that every version of these (real or simulated) passes |
| `webcam` | Takes pictures from real webcams through the camera interface of macOS, Windows or Linux. It keeps the newest picture, and locks focus, exposure and white balance where the camera allows it. Not yet tested with a real webcam |
| `sim` | Simulates the hardware: robot arms, a robot hand with sixteen motors, webcams, a person's hand, a heater and a thermometer, a second family of motors with its own units, and machines whose motors do not turn one joint each (`unit-<seed>`). Those machines have gears, one motor on two parts, and closed loops (parts joined in a ring) that are calculated exactly. One of them has a pump and a heater. The program learns a large slide, such as a rail under an arm, but no small sliding parts yet |
| `vision` | Follows points on the machine from picture to picture, and notices a camera that was moved |
| `neural` | Finds those points with a small neural network, LocoTrack, on the processor (decision 0010). `vision` then places them more exactly |
| `estimator` | Calculates the cameras and the joints together, says how sure it is, picks the next pose (set of motor positions) that teaches the most, and finds a moved camera again |
| `learner` | Runs the learning routine: chooses poses and searches for how far each joint can go |
| `motion` | Checks for collisions, takes target places for the tip, and works out paths and their timing |
| `sequence` | Handles sequences (lists of movement steps): the sequence file, motions that a person showed by hand, and the plan of a whole sequence |
| `control` | Turns a drag, a held button or a plan into target joint positions, 50 times a second |
| `safety` | Holds the rules of the safety process, its messages, and the code that other parts use to talk to it |
| `usb-motors` | Finds real motors on the only USB port, or on the ports that the user names, and talks to them in four protocols. It sends no goal farther ahead than about 0.2 seconds of motion. Only the safety process opens it. No real motor has been moved with it yet |
| `body` | Finds the solid shape of each part from its outlines in the pictures |
| `weights` | Estimates the weight of each part from what the motors report |
| `touch` | Touches a table gently with the tip, as extra evidence |
| `session-log` | Writes the record of a session. Entries are only added, never changed |
| `plugins` | Defines the plugin interfaces (version 1, which does not change: `docs/PLUGINS.md`), runs plugins in both ways, replaces a running plugin, and replays recorded calls |
| `protocol` | Defines the one set of commands and reports |
| `workbench` | Joins everything for the window and the command line |
| `cli` | The program `arm`. It also lists and sets outputs, and makes new plugins from templates |

A machine can branch, like the fingers of a hand. It then has a tip (the far end, such as a fingertip) at the end of each branch
(`motion::find_tips`). The program calculates several tips together, and a sequence step can hold a
target place for each.

A closed loop is a ring of parts. Motors drive only some of its joints. The other joints, called passive joints, follow.
`mechanism::solve_passive` calculates the passive joints from the driven ones, for collision checks,
plans and the ghost (the pale copy that previews a move).

`crates/workbench/tests/boundaries.rs` fails when a core crate names an arm, a device or an operating
system, or when anything but the safety process opens a motor.

Some motors only count the steps that were sent, and do not measure where they are. For these, `learner` (`start_look.rs`)
keeps what the start position looks like, and `workbench` (`zero`, `arm/step_check.rs`) compares it with new pictures: after
power-on, and now and then while driving. `safety` (`counts.rs`) keeps the corrected counts on the side of the main program.
All looks at a resting machine leave out the first pictures (`resting.rs`), because a webcam can give an old one.

## Devices

The program reaches hardware only through four interfaces (fixed sets of commands), in the `device`
crate. A simulated device and a real one look the same through them. Each row is one interface.

| Interface | What it is | Facts that each device gives |
|---|---|---|
| `MotorBus` | Motors | Range, top speed, what it reports |
| `Camera` | Cameras | Picture size |
| `OutputBus` | Anything else that acts on the world or sends something out: pump, valve, heater, lamp | What it acts on, unit, safe range, value at rest, rate, delay |
| `InputBus` | Any sensor that the machine already has: pressure, temperature, switch, force | What it measures, unit, safe range, rate, delay |

The simulator and real hardware are two versions (backends) of the same interfaces. There is code for real webcams
(`webcam`) and for real motors (`usb-motors`), and neither is tested with a real device yet. An option at program start
picks each one. Every backend must pass the same interface tests. The core of the
program never learns which backend it has. No device says what type of machine it is part of.

The safety process also controls the outputs and inputs:

- An output is set only while the machine is ready. Its value is cut to the safe range and sent no
  faster than its rate.
- Every output goes to its value at rest when you press stop, when you guide the machine by hand,
  when the main program is lost and when the program ends.
- A reading outside the safe range of an input, two times in a row, stops the machine.
- The window shows outputs and inputs in a drawer of the Drive screen. The commands `arm devices` and
  `arm output` show and set them.

To use a family of motors that the program has no code for, you add a driver plugin
(`--motors plugin:<name>`). `crates/plugins/examples/count_servo` is one, for the second simulated
family. With the start option `--sim-shape`, the simulated cameras see the arm of this motor family. The safety process starts the driver and
is the only one that calls it. You approve it by name. When a driver fails to answer in 100 ms, the
safety process stops and does not call it again. It first closes the input of the driver, so that the
driver can put its devices at rest. A driver that hangs or crashes cannot do that, so real hardware
needs its own watchdog (a timer that stops the hardware when commands stop) and a power cutoff.

## Data flow

A command goes from you to the motors in five steps.

1. The window or the command line sends a command. The workbench accepts it or says why not.
2. A separate task (a planner thread) turns a target or a sequence into joint positions with times. The ghost arm in
   the window shows them first.
3. The control loop sends the target positions of each cycle to the safety process, as one JSON
   message per line.
4. The safety process checks each target, sends it to the motors and reports their readings. It holds
   the arm when the workbench is silent for 100 ms while a motor moves or an output is on.
5. Targets, readings, stops and learned models go into the session record. Pictures also go there
   with `--record-pictures`.

Slow work (planning, learning, loading a plugin, the search for a moved camera) never runs in the
control loop.

While it learns, the window shows the program's present, unfinished answer. The workbench sends it as
a `draft` message (at most one in two seconds), and its pose (set of motor positions) in the `draft`
field of each state message. Nothing plans, moves or saves with a draft.

The window draws every machine from the links and joints in the model. It draws a wide or flat part
as a shell around the points (spots followed in the pictures) on it. This changes only the drawing:
`Link.shape`, which plans and collision checks use, stays as it is.

## Learning

The program learns a machine in four steps. The [method pages](docs/methods/README.md) explain each
one.

1. Each motor moves alone. Then the arm goes to the positions that are expected to shrink the errors
   the most.
2. One calculation finds the lenses, the camera positions, the joint axes (the line that each joint
   turns about) and the gear ratios.
3. Each joint moves slowly outward with little torque (turning force) to find where it ends. An end counts as proven
   only when a firmer push and a second look agree.
4. Space below the lowest place that the arm has reached counts as blocked.

## Key technical decisions

These choices shape the whole code. The reasons for them and others are in `docs/decisions/`.

- The program does not set up (calibrate) the camera first. It calculates the camera together with
  the machine.
- It takes measurements while the machine is still.
- The model of the machine is a network: the links are its points and each joint connects two of them.
- One small safety process controls the motors.
- The program and the point tracker are written in Rust, and plugins use WebAssembly (a portable
  format that runs in a sandbox, cut off from the rest of the computer). The neural
  network that finds points is a file in ONNX format, which ONNX Runtime runs on the processor
  (decision 0010). Without that library, the built-in engine rten runs it.
- The project uses libraries with permissive licenses (MIT, BSD, Apache 2.0) before it writes new
  code.
