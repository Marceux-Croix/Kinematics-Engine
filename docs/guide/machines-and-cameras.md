# Machines and cameras

You can try the program on simulated machines and webcams, with no hardware. You choose both when you start the program,
as in this example with a robot hand and two cheap webcams:

```bash
cargo run --release -p workbench -- --motors sim:leap --camera sim:front-poor --camera sim:side-poor
```

This choice only connects the simulated motors. The learning part of the program receives no information about the
machine. Simulated arms work (18 of 20 runs with one webcam of 1920 x 1080 pixels in a recommended position). A four-bar linkage (four bars joined in
a ring) worked in 22 of 40 runs. The hand is not reliable, and small sliding parts do not work.

![Drawings of a robot arm, a four-bar linkage and a robot hand, each with its learned joints as dots](../images/any-machine.svg)

Each row below is one machine that you can name after `--motors`.

| Value for `--motors` | Machine |
|---|---|
| `sim:so101` | SO-101, a small desktop arm with motors that turn |
| `sim:cr10+gripper` | Shape of the Dobot CR10 arm, smooth and white, with a gripper |
| `sim:tm12+gripper` | Shape of the Techman TM12 arm, with a gripper |
| `sim:leap` | LEAP hand, with four fingers and sixteen motors |
| `sim:fourbar:<number>` | A four-bar linkage: one motor moves three connected parts. Each number gives other lengths |
| `sim:unit-<number>` | A small test machine with sliding jaws and a roller; the program does not learn it yet |
| `sim:random:<number>:<joints>` | A random arm with 1 to 12 joints (places where two parts move against each other, like an elbow) |
| `sim:desktop`, `sim:bare`, `sim:gripper` | A simple arm with printed marks, without marks, and with a gripper |

The simulated SO-101, CR10, TM12 and LEAP hand have the shape of the real products; the real products have not been
tested. The shape files come from their makers under
open licenses. Each folder in `crates/sim/assets/` contains the license.

## Webcams

The camera setting says where each simulated webcam stands. Each row is one choice for `--camera`.

| Value for `--camera` | Position of the webcam |
|---|---|
| `sim:front`, `sim:side` | Two recommended positions |
| `sim:110:50:1.5` | Your own position: direction 110 degrees, 50 degrees up, 1.5 robot lengths away |

Add `-poor` to simulate a cheap webcam, with noise, blur, unstable focus, compression and repeated pictures. Use `--camera`
more than once to add more webcams.

![A simulated arm in front of six backgrounds](../evidence/so101-six-scenes.jpg)

## Real robots

The program can connect to several families of real motors, but it has moved no real motor yet. See
[Real motors](real-motors.md). For other motors, write a small add-on, a [driver plugin](../PLUGINS.md). A real webcam is
part of the last step of the [roadmap](../../ROADMAP.md).
