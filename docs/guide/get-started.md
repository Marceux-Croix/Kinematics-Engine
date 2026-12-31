# Get started

You need [Rust](https://rustup.rs), [Node.js](https://nodejs.org) and a browser. The program starts with a simulated
robot arm and two simulated webcams. You can also connect
[real webcams](machines-and-cameras.md#real-webcams) and [real motors](real-motors.md), but this has not been tested
with real ones yet.

```bash
(cd ui && npm ci && npm run build)   # builds the window
./scripts/get-runtime.sh             # optional: a faster library, once (Windows: scripts\get-runtime.ps1)
cargo build --release --workspace
cargo run --release -p workbench
```

Open <http://localhost:8740>.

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

## Problems

| Problem | Solution |
|---|---|
| The message "The simple tracker is used, which finds fewer points" | The folder `models/locotrack` is missing or damaged. Get the repository again |
| The page does not open | Build the window: `(cd ui && npm run build)` |
| Another program uses the port | Start with another one: `cargo run --release -p workbench -- --port 8750` |
| A joint was not learned | See [the messages and what helps](learning.md#messages) |
