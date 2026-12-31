# Machines and cameras

You can try the program on simulated machines and webcams, with no hardware. You choose both when you start the program,
as in this example with a robot hand and two cheap webcams:

```bash
cargo run --release -p workbench -- --motors sim:leap --camera sim:front-poor --camera sim:side-poor
```

This choice only connects the simulated motors. The learning part of the program receives no information about the
machine. Simulated arms work (all 20 runs with two webcams of 1920 x 1080 pixels in recommended positions, and 16 of 20 with one). A four-bar linkage (four bars joined in
a ring) worked in 22 of 40 runs. The hand worked in all 10 runs of its last
test, with two webcams. Small sliding parts do not work.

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

## Which webcams to use

**Use two ordinary webcams with 1920 x 1080 pixels, about 60 degrees apart.** They do not have to be the same model. The chart shows
simulated runs with a robot arm, with the webcams in recommended positions:

![Runs that learned the whole arm: one webcam of 1280 x 720 pixels 11 of 20, one of 1920 x 1080 16 of 20, one cheap 4K webcam 16 of 20, one sharp 4K webcam 17 of 20, two different webcams 14 of 16, two webcams of 1920 x 1080 20 of 20](../images/chart-webcams.svg)

| What you have | What to expect |
|---|---|
| One webcam with 1280 x 720 pixels, for example in an older laptop | It works in about half of the runs. Add a second webcam |
| One webcam with 1920 x 1080 pixels | It works in most runs. A joint near the tip can stay unknown |
| Two different webcams, for example the one in the laptop and one on USB | [Works well](../trials/two-different-webcams.md). The program finds the lens of each one by itself |
| One 4K webcam | [Hardly better](../trials/large-picture-test.md) than one with 1920 x 1080 pixels. The program uses at most 1920 x 1080 pixels of a real webcam |
| Two webcams with 1920 x 1080 pixels | The best result: the whole arm in all 20 runs |

A robot hand always needs two webcams, because the fingers hide each other.

## Real webcams

The program can take pictures from the webcams of your computer. **This has not been tested with a real webcam yet.**

Connect the webcams, then list them. Listing takes no picture:

```bash
cargo run -p cli -- cameras
```

Then name them at the start:

| Value for `--camera` | Webcams |
|---|---|
| `usb` | Every webcam that the computer has, also one that is built in |
| `usb:2` | The webcam with number 2 in the list |
| `usb:logi` | The one webcam whose name contains "logi". Large and small letters are the same |

[Where to put the webcam](learning.md#where-to-put-the-webcam) says how far away and how high.

- **Start.** Each webcam runs for a few seconds and sets its focus, exposure and white balance by itself. The program then
  locks them. Do not put anything in front of the webcam in this time.
- **A setting that cannot be locked.** The program says so and goes on. A change of focus changes the lens values that the
  program calculates, so the result can be less exact. A webcam with a fixed focus can get this message for its focus,
  although the focus never changes. If you can, switch off the automatic settings with the program of the camera maker.
- **Two webcams of the same model** get different names, for example "Webcam" and "Webcam (2)". The order follows the
  USB ports, so leave each webcam in its port.
- **Picture size.** The program takes the largest size up to 1920 x 1080 pixels that the webcam gives at 10 pictures each
  second or more.
- **An unplugged webcam** is reported as lost. Plug it in again and start the program again.
- **After the program ends,** a webcam can keep its locked settings, so that another program gets a picture that does not
  focus. Unplug it and plug it in again. The next start of this program switches the automatic settings on again.

| System | What you need to do | What the program can lock |
|---|---|---|
| macOS | The first time, allow the camera for the app that starts the program (for example Terminal). You can change this in System Settings > Privacy & Security > Camera | What macOS offers for this webcam. For many USB webcams this is little or nothing |
| Windows | Camera access must be on for desktop apps (Settings > Privacy & security > Camera) | Focus, exposure and white balance, where the webcam offers them |
| Linux | Your user must be allowed to open `/dev/video*`, usually through the `video` group | Focus, exposure and white balance, where the webcam offers them |

Not tested with a real webcam on any system: opening, picture sizes and formats, colors, the locks, the macOS permission
question, unplugging, two webcams at one time, and the delay inside a webcam between a movement and the picture of it. The tests that
need no webcam pass on macOS, Linux and Windows. To run the test for real webcams, which takes pictures, use `cargo test -p webcam -- --ignored`.

## Real robots

The program can connect to several families of real motors over USB, but it has moved no real motor yet. See
[Real motors](real-motors.md). For other motors, write a small add-on, a [driver plugin](../PLUGINS.md). The test with a
real robot is the last step of the [roadmap](../../ROADMAP.md).
