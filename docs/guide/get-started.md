# Get started

The program starts with a simulated robot arm and two simulated webcams, so you need no hardware. You can also connect
[real webcams](machines-and-cameras.md#real-webcams) and [real motors](real-motors.md), but this has not been tested
with real ones yet.

## What you need

| Tool | Version | Where to get it |
|---|---|---|
| Git | any | [git-scm.com](https://git-scm.com) |
| Rust | 1.95 or newer | [rustup.rs](https://rustup.rs). If you have it already: `rustup update` |
| Node.js | 22.12 or newer, with an even first number (22, 24, 26) | [nodejs.org](https://nodejs.org) |
| A C compiler | any | See the table below |
| A browser | a present one | |

| System | C compiler |
|---|---|
| macOS | `xcode-select --install` |
| Linux (Debian, Ubuntu) | `sudo apt install build-essential` |
| Windows | [Build it on Windows](../evidence/p4-windows.md#build-it-on-windows) |

You also need about 2 GB of free disk space and a connection to the internet for the first build. Afterward, the program
works without the internet.

## Get and build the program

```bash
git clone https://github.com/Marceux-Croix/Kinematics-Engine.git
cd Kinematics-Engine
(cd ui && npm ci && npm run build)   # builds the window
./scripts/get-runtime.sh             # optional: a faster library, once (Windows: scripts\get-runtime.ps1)
cargo build --release --workspace
cargo run --release -p workbench
```

The build took a little more than a minute on a fast laptop, and it can take much longer on a slower one. When the program says
`Open http://localhost:8740 in a browser`, open <http://localhost:8740>.

**The space bar stops the robot at any time, on every screen.**

## The optional library

A neural network follows points on the robot in the pictures. The program can always run it, on macOS, Windows and Linux.
`scripts/get-runtime` downloads a library that runs the same network faster (ONNX Runtime from Microsoft, MIT License).
One learning run took 21 minutes with the library and 22 without it, with the same result.

On Windows, that library also needs the Microsoft Visual C++ Redistributable (x64), which many computers have. Without it, the
program uses its own part.

## 1. Connect

![The Connect screen](../images/film/window-connect.jpg)

The screen shows the motors and the cameras that the program found. Check that nobody is near the robot, then press **The area is
clear**. This unlocks the motors. The robot does not move yet.

## 2. Learn

Press **Learn this machine**. The robot now makes small moves, and the program watches them. Blue lines on the camera
picture and parts in the 3D view show what it has found. Transparent parts are not certain yet.

![A robot arm learns its own shape](../images/film/learn-arm.gif)

## 3. Drive

After learning, drag the ball at the tip of the robot, or click a point in a camera picture. A transparent copy of the robot
shows the move first. Then the robot makes the move.

![The Drive screen](../images/film/window-drive.jpg)

## Next steps

- [Learn more about learning](learning.md) and where to put the webcam
- [Build a routine](sequences.md)
- [Try another machine](machines-and-cameras.md), for example a robot hand
- [Help with the project](../../CONTRIBUTING.md)

## Problems

| Problem | Solution |
|---|---|
| The message "The simple tracker is used, which finds fewer points" | The folder `models/locotrack` is missing or damaged. Get the repository again |
| `rustc ... is not supported` or `requires rustc` | Rust is too old. Run `rustup update` |
| `linker 'cc' not found` | The C compiler is missing. See [what you need](#what-you-need) |
| The page does not open | Build the window: `(cd ui && npm run build)` |
| Another program uses the port | Start with another one: `cargo run --release -p workbench -- --port 8750` |
| A joint was not learned | See [the messages and what helps](learning.md#messages) |
