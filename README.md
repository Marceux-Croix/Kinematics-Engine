<p align="center">
  <img src="docs/images/banner.svg" alt="Kinematics Engine: a robotic kinematics self-learning and control tool using only a webcam" width="100%">
</p>

<p align="center">
  <a href="docs/guide/get-started.md"><b>Get started</b></a> ·
  <a href="docs/guide/how-it-works.md"><b>How it works</b></a> ·
  <a href="docs/guide/results.md"><b>Test results</b></a> ·
  <a href="docs/README.md"><b>All documentation</b></a>
</p>

Before a computer can move a robot's hand to a cup, it must know the robot's body: how long each part is, where the
joints are, and which motor turns which joint. Today a person has to measure or write all of this.

**The goal: the robot finds it out by itself.** You connect the robot, point an ordinary webcam at it and press a button. The
robot makes small moves and the program watches. Then it has a 3D model of the robot, and you can move the robot by dragging
its hand on the screen.

**Today this works in a simulation.** The simulation uses the shapes of robots that you can buy, and pictures as poor as those of
a cheap webcam. The program does not know the shape of the simulated robot. It has to find it from the pictures.

This project is a work in progress. It can connect to real webcams and motors, but this has not been tested
with real ones yet. Learning does not succeed in every run. See [what still has to be done](#what-still-has-to-be-done).

<p align="center">
  <img src="docs/images/film/learn-arm.gif" alt="Camera picture of a robot arm. Blue lines appear on it, one part after the other" width="100%">
</p>
<p align="center"><i>A simulated robot arm learns its own body. Each blue line is a part that the program has understood.</i></p>

You do not measure anything. You do not have to say where the webcam stands or what kind of machine it is. The program needs
no special graphics card and no internet connection.

## How it works

<img src="docs/images/how-it-works.svg" alt="Four steps: the program moves one motor, follows points on the robot, calculates the shape, and checks its answer" width="100%">

Measuring with a camera normally starts with a careful setup of the camera. This program needs none, because it knows how
far it turned each motor. Think of a cup on a turntable. You can walk around the cup, or you can stand still and turn
the table. You see the same pictures. The program uses this: the turning robot shows it both the shape of the robot
and the place of the camera.

<img src="docs/images/arm-teaches-camera.svg" alt="On the left a camera moves around a part. On the right the part turns in front of a still camera. The three pictures below are the same in both cases" width="100%">

The program also checks its own answer. When it cannot see a joint well enough, it says so and tells you what helps, for
example a sticker on a smooth part.

[How it works, in simple words](docs/guide/how-it-works.md) · [Every step in detail](docs/methods/README.md)

## What has been tested

<img src="docs/images/any-machine.svg" alt="Drawings of a robot arm, a four-bar linkage and a robot hand" width="100%">

Every test so far used simulated machines. No real machine has been learned yet.

| Simulated machine | Does it work? | Test |
|---|---|---|
| Robot arms with six joints: the shapes of the SO-101, the Dobot CR10 and the Techman TM12 | **Yes, mostly** | **With two webcams** in recommended positions, the program learned the whole arm in all 20 runs of the last test. With one webcam it was 16 of 20. The pictures had 1920 x 1080 pixels |
| Four-bar linkage: four connected bars, moved by one motor | **Partly** | It learned all bars in 22 of 40 runs, always correctly. In the others it said that it was not sure |
| Robot hand with 16 motors | **Yes, with two webcams** | In all 10 runs of the last test, the program learned at least 12 of the 16 joints. Each fingertip that it found was right within 3.5 mm, and no joint was wrong. In 3 runs it did not find one of the four fingertips |
| Robot arm that slides along a rail | **Yes, in a first test** | It learned the slide in all eight runs. In one run it also stated a wrong joint at the end of the arm |
| Small machine with parts that slide a few millimeters | **No** | Six runs, and the program did not learn a moving part |

The hand needed four tests. After each one that failed, the causes were corrected, and the next test used new camera positions:

<img src="docs/images/chart-hand.svg" alt="Bar chart of the robot hand tests. Runs that met every limit: first test 6 of 10, second test 6 of 10, third test 7 of 10, fourth test 10 of 10" width="100%">

The program has no list of machine types, so other machines are possible in principle. Only the ones in this table have been
tried.

## How good is the result?

After learning, the program predicts where the robot's hand is. For an arm of one meter, this prediction was typically
**2 millimeters** off. When the program says that it has learned a joint, the direction of the joint should be right within
5 degrees. In the last
test this was so in all 30 runs with two webcams. With one webcam, one joint in 30 runs was wrong, by 16 degrees: the webcam
stood at the side, almost as low as the table.

It does not always learn the whole arm. The place and the number of webcams matter most: use two if you can. They can be
[different models](docs/guide/machines-and-cameras.md#which-webcams-to-use). A picture of 1920 x 1080 pixels works better than one of
1280 x 720, and a 4K webcam hardly helps. The chart shows the last test:

<img src="docs/images/chart-exam.svg" alt="Bar chart. Webcam in a recommended position: 16 of 20 runs with one webcam of 1920 x 1080 pixels, 20 of 20 with two, and 11 of 20 with one of 1280 x 720. In a random position: 4 of 10, 8 of 10 and 3 of 10" width="100%">

The robots stood in front of quiet and busy backgrounds:

<img src="docs/images/scenes.jpg" alt="Nine pictures of robot arms: on a full desk, and in front of a curtain, bricks, a person who walks by, tiles, posters, screens, books and a carpet" width="100%">

[All test results, with the failures](docs/guide/results.md)

## What still has to be done

**Before it can work with a real robot**

| Open point | Today | Done when |
|---|---|---|
| Real webcams | The program can open them, but this was not tested with a real webcam. See [Real webcams](docs/guide/machines-and-cameras.md#real-webcams) | It takes pictures from an ordinary USB webcam on macOS, Windows and Linux |
| Real motors | The program can drive Feetech and Dynamixel servos, MKS closed-loop steppers, and open-loop steppers on a GRBL controller. This was tested only with simulated motors. See [Real motors](docs/guide/real-motors.md) | A driver moves the motors of a first real arm, and reads their positions |
| Test with a real robot | Not started | A real arm passes the same tests as the simulated arms |

**Before it is reliable in the simulation**

| Open point | Today | Done when |
|---|---|---|
| Find every joint | With two webcams in recommended positions, no run missed a joint. With one webcam, 4 of 20 runs did, and 9 of 20 with a small picture of 1280 x 720 pixels. Smooth parts that turn about their own length are the hardest | The program learns the last joint of smooth arms too |
| Learn faster | At recommended positions, an arm took 12 minutes in a typical run of the last test with one webcam and 17 with two, but up to 40 and 43 minutes in a difficult one | Every arm takes at most 15 minutes |
| Four-bar linkages | Every answer in the last test was right, but at recommended positions only 7 of 10 runs gave an answer with one webcam, and 5 of 10 with two | At least 8 of 10 runs give an answer, and no answer is wrong |
| Robot hands | All 10 runs of the last test met every limit. But in 3 of them one of the four fingertips was not found, and a run took 41 to 105 minutes | The program finds all four fingertips in every run, and needs less time |
| Small parts that slide | Six runs, and no moving part was learned. A large slide, a rail under an arm, was learned | The program learns small sliding parts from webcam pictures |
| Windows | It builds there with free tools, all tests pass, and it learns a simulated arm. No real webcam or motor was tried | A real webcam and a real motor work on Windows |

**Not started**

| Planned | What it means |
|---|---|
| Hands moved by cords | Fingers that cables pull, as in a human hand |
| Find objects | The webcams find objects on the table, and the robot picks them up |
| Learn by watching | A person does a task, and the robot does the same |

While this work goes on, commands, files and screens can change. [All known problems](docs/guide/results.md#known-problems) ·
[Plan with all tests](ROADMAP.md)

## What you can do with the learned robot

**Drive it.** In the simulation, drag its hand on the screen, or click a place in the camera picture. A transparent copy shows the move
before the robot makes it.

<img src="docs/images/film/window-drive.jpg" alt="The program window: a 3D model of the robot arm, two camera pictures, and a red Stop button" width="100%">

**Teach it a routine.** Save positions one by one, or take the robot by the hand and show the motion. Then let it repeat them.

<img src="docs/images/film/run-sequence.gif" alt="The robot arm moves through four saved positions while the list of steps shows which one is active" width="100%">

**Take the model with you.** Save it as a URDF or MuJoCo file. Most other robot software reads one of these formats.

## Try it

You need Git, [Rust](https://rustup.rs) 1.95 or newer, [Node.js](https://nodejs.org) 22.12 or newer, a C compiler and a browser
([details for each system](docs/guide/get-started.md#what-you-need)). You do not need a robot, because the program brings a simulated one.

```bash
git clone https://github.com/Marceux-Croix/Kinematics-Engine.git
cd Kinematics-Engine
(cd ui && npm ci && npm run build)
./scripts/get-runtime.sh
cargo build --release --workspace
cargo run --release -p workbench
```

The line with `get-runtime.sh` is optional: it makes the learning a little faster. On Windows, use `scripts\get-runtime.ps1`
([details](docs/guide/get-started.md#the-optional-library)).

Then open <http://localhost:8740>, press **The area is clear**, and
press **Learn this machine**. The space bar stops the robot at any time.

[Step by step, with pictures](docs/guide/get-started.md) · [Other machines and cameras to try](docs/guide/machines-and-cameras.md)

## Safety

Only one small part of the program can reach the motors. Everything else must ask it, and it refuses or cuts each
request that goes too far.

<img src="docs/images/safety.svg" alt="The window, typed commands, the learning and plugins send requests to the safety process. It limits speed and force, and stops the motors on high load, heat or a lost connection" width="100%">

This is not certified safety equipment. With a real robot you need a power switch within reach, and nobody may stand
where the robot moves. [More about safety](docs/guide/safety.md)

## Plan

<img src="docs/images/roadmap.svg" alt="Thirteen steps from the first test to a real robot. The first two, the steps for driving and the robot hand are done, three are partly done, and the others have not started" width="100%">

[The steps and their tests](ROADMAP.md) · [Why this project exists](BIG_IDEA.md)

## For developers

The program is written in Rust, and its window in TypeScript. It runs on macOS, Linux and
[Windows](docs/evidence/p4-windows.md#build-it-on-windows).

[Contribute](CONTRIBUTING.md) · [How the program is built](ARCHITECTURE.md) · [Write an add-on](docs/PLUGINS.md) · [The complete design](docs/DESIGN.md)

## License

[MIT](LICENSE). You may use, change and share the program, also in your own products.

The shapes of the simulated robots, the neural network and the fonts come from other makers under their own open licenses. Each
license is in the same folder: [robots](crates/sim/assets), [neural network](models/locotrack), [fonts](ui/public/fonts).
