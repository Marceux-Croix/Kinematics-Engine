# Real motors

> **No real motor has been moved with this part yet.** All tests use simulated motors that answer byte by byte, as the
> manuals of the makers describe. Read [Safety](safety.md) first. Keep a power switch within reach, and start with a
> machine that cannot hurt anyone.

The program finds the motors by itself. You do not say what kind they are. Connect the adapter to USB, switch on the
power of the motors, and start:

```bash
cargo run --release -p workbench -- --motors usb --camera <camera>
```

| Value for `--motors` | What is searched |
|---|---|
| `usb` | Every USB serial port. The motors on all ports become one machine |
| `usb:<port>` | One port, for example `usb:/dev/ttyUSB0`, `usb:/dev/cu.usbmodem1101` or `usb:COM3` |

With `usb`, the program sends short requests to each USB serial port. Unplug other serial devices, such as a 3D printer,
or name the port. A port without motors takes about 12 seconds.

## Motors that work with it

| Motors | Set them up like this first |
|---|---|
| Feetech STS bus servos, such as the STS3215 of the SO-101 arm | Position mode. Give each servo its own id |
| Dynamixel X series with protocol 2.0, such as those of the LEAP hand | Operating mode 3, 4 or 5, and a drive mode with speeds. Give each servo its own id. For many servos, set 1,000,000 bits per second or more |
| MKS SERVO28D, 35D, 42D and 57D, closed-loop steppers with RS485 | Firmware 1.0.7 or newer, calibrated, mode `SR_vFOC` or `SR_CLOSE`, addresses 1 to 16. Set 115,200 bits per second or more |
| Open-loop steppers on a controller with GRBL 1.1 or grblHAL, up to 3 axes | `$1=255`, so that the motors hold when they stand still, and `$13=0`. Set `$100` to `$102` and `$110` to `$112` for your machine |

All motors on one port must have the same protocol and the same line speed. The program never changes the permanent
settings of a motor. When a setting is wrong, it says which one, and starts nothing.

Feetech SCS servos are refused. Their torque can be limited only in permanent memory.

## What happens at the start

1. The program looks for motors with requests that only read. Nothing can move.
2. It checks every motor. If one cannot be used, no motor gets torque.
3. Each motor gets a low speed cap, a low torque cap, and its present position as its goal. Then its torque comes on.
4. If a motor moves while its torque comes on, its torque goes off and the program stops.
5. No motor moves before you confirm that the area is clear. The top speed is then 0.5 radians (29 degrees) per second.

When the program ends or the USB cable is pulled, the motors keep holding with the last caps. Switch their power off to
free them. Support the machine first.

## When something goes wrong

- **A motor stops answering.** After 2 missed answers in a row it counts as lost, and the machine stops. In a simulated
  line this takes less than a quarter of a second.
- **An answer is damaged.** It is thrown away. The program uses the last good position once, and then counts the motor
  as lost.
- **A motor lost its power for a moment.** It holds the place where it is when it comes back. A motor that counts its
  turns has forgotten its position then, so it stays lost until you start the program again.

## Steppers without a position sensor

An open-loop stepper does not measure its position. The controller counts the steps that it sends.

- **The program cannot feel a block.** The count goes on while the motor stands still. These motors get at most 0.3
  radians (17 degrees) per second. Only the camera shows whether something moved.
- **There is no torque limit.** You set the current by hand on the driver board. Set it low.
- **The angles have an unknown scale.** The controller does not say how many steps make one turn. The program takes 3200
  (200 full steps with 16 microsteps). With other motors or drivers, every angle is wrong by one factor. The program can
  learn this factor from the pictures like a gear. The speed is wrong by it too: with full steps, the motor turns 16
  times faster than the program thinks. Lower `$110` to `$112` in that case.
- **You cannot guide the machine by hand.** The count would be wrong afterward.
- **The zero is where the controller started.** Put the machine in the same position each time before you switch it on.
  This is also true for the MKS steppers and for servos that turn more than once.

## Number of motors on one port

The program reads all motors every 20 milliseconds. These times were measured on a simulated line, with one goal for each
motor and an adapter that adds 1 millisecond. The motors themselves add a short delay that you can set in them.

| Motors | Line speed in bits per second | Time |
|---|---|---|
| 16 Feetech | 1,000,000 | 4 ms |
| 16 Feetech | 115,200 | 23 ms, too slow for 20 ms |
| 16 Dynamixel | 4,000,000 | 3 ms |
| 16 Dynamixel | 1,000,000 | 7 ms |
| 1 MKS | 38,400 | 14 ms |
| 3 MKS | 38,400 | 33 ms, too slow for 20 ms |
| 6 MKS | 115,200 | 30 ms, too slow for 20 ms |
| 3 GRBL axes | 115,200 | 5 ms |

When it takes longer than 20 milliseconds, every reaction is later by that time. When reading alone takes longer than 40
milliseconds, the program refuses to start and asks for a higher line speed. Some adapters (with an FTDI chip) hold each
answer back for up to 16 milliseconds. Set their latency timer to 1 millisecond.

## Not tested

- Any real motor, adapter or controller. The simulated ones follow the manuals, and a real one can differ.
- How far a motor turns when its torque comes on under load.
- Whether an open-loop stepper snaps to its nearest step when the controller starts.
- Real USB delays, damaged cables, and electrical noise.
- Windows and Linux ports. The code is written for them, but was run only on macOS.
- MKS steppers with several motors on one line. They also report by themselves when they arrive, and two such reports can
  damage each other. Switch that report off if motors get lost.

## Add another protocol

Write a module in `crates/usb-motors/src` that implements the `Protocol` trait in `protocol.rs`, and add it to `identify`
in `identify.rs`. It gives facts, readings, goals, caps and torque. The safety rules are in `chain.rs` and are the same
for every protocol.

- Identify the motors with requests that only read.
- Name the public manual of the maker in the module header. Test the frames with the examples of the manual.
- Add a simulated device to `src/doubles` and run `device::conformance::check_motor_bus` with it.
- Read back or confirm each cap. Never write permanent memory.

You can also write a [driver plugin](../PLUGINS.md) in any language, without a change to the program.
