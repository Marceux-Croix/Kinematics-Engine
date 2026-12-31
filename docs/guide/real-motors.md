# Real motors

> **No real motor has been moved with this part yet.** All tests use simulated motors that answer byte by byte, as the
> manuals of the makers describe. Read [Safety](safety.md) first. Keep a power switch within reach, and start with a
> machine that cannot hurt anyone.

> **Warning: never search a port with another motor controller.** To find your motors, the program sends bytes to the
> port. Some controllers take each byte as a speed and run their motors at once, for example a Sabertooth in its
> simplified serial mode. Search only the ports of motors in the table below.

The program finds the motors by itself. You do not say what kind they are, except for open-loop steppers, which need one
number.

1. Unplug every other motor controller and serial device.
2. Support the machine, so that it cannot fall when the motors get torque or when a start fails.
3. Connect the adapter to USB and switch on the power of the motors.
4. Start the program:

```bash
cargo run --release -p workbench -- --motors usb --camera <camera>
```

| Value for `--motors` | What is searched |
|---|---|
| `usb` | The only USB serial port of the computer. With two or more, the program opens none, names them, and asks you to choose |
| `usb:<port>` | One port, for example `usb:/dev/ttyUSB0`, `usb:/dev/cu.usbmodem1101` or `usb:COM3` |
| `usb:<port>,<port>` | Several ports. Their motors become one machine |

A port without motors takes about 12 seconds.

On Linux, your user must be allowed to open the port, usually through the group `dialout`:
`sudo usermod -aG dialout $USER`. Then log out and in again.

## Motors that work with it

| Motors | Set them up like this first |
|---|---|
| Feetech STS bus servos, such as the STS3215 of the SO-101 arm | Position mode. Give each servo its own id. A servo without an angle range, which turns more than once, also needs bit 4 of its phase (address 18), so that it reports its turns |
| Dynamixel X series with protocol 2.0, such as those of the LEAP hand | Operating mode 3, 4 or 5, and a drive mode with speeds (bit 2 off) that does not turn the torque on by itself (bit 3 off). Give each servo its own id, and set the secondary id (address 12) to 255, which means none. For many servos, set 1,000,000 bits per second or more |
| MKS SERVO28D, 35D, 42D and 57D, closed-loop steppers with RS485 | Firmware 1.0.7 or newer, calibrated, mode `SR_vFOC` or `SR_CLOSE`, addresses 1 to 16. Set 115,200 bits per second or more |
| Open-loop steppers on a controller with GRBL 1.1 or grblHAL, up to 3 axes | The option `--steps-per-turn` (see below). `$1=255`, so that the motors hold when they stand still, and `$13=0`. Set `$100` to `$102` and `$110` to `$112` for your machine |

All motors on one port must have the same protocol and the same line speed. The program never changes the permanent
settings of a motor. When a setting is wrong, it says which one, and starts nothing.

Feetech SCS servos are refused. Their torque can be limited only in permanent memory.

## What happens at the start

1. The program looks for motors with requests that only read. None of the motors in the table can move.
2. It checks every motor. If one cannot be used, no motor on its port gets torque, and the program stops.
3. Each motor gets a low speed cap, a low torque cap, and its present position as its goal. Then its torque comes on.
4. If a motor moves while its torque comes on, its torque goes off and the program stops.
5. For one more second, a motor that runs off is let go.
6. No motor moves before you confirm that the area is clear. The top speed is then 0.5 radians (29 degrees) per second.

When the program ends, the motors keep holding with the last caps. Switch their power off to free them. Support the
machine first.

## When something goes wrong

- **The program is killed or the USB cable is pulled.** The motors get no word of it. Each one goes on to the last goal
  that it got, and holds there. The program never sends a goal farther away than the motor gets in about 0.2 seconds, or
  0.1 radians (6 degrees) for a motor that lags behind. At the top speed of 0.5 radians per second, both are 0.1 radians.
  The program does not use the bus watchdog of Dynamixel or the heartbeat of the MKS steppers: their manuals do not say
  that the motor still holds after such a stop.
- **A motor stops answering.** After 2 missed answers in a row it counts as lost, and the machine stops. In a simulated
  line this takes less than a quarter of a second.
- **An answer is damaged.** It is thrown away. The program uses the last good position once, and then counts the motor
  as lost.
- **A motor missed an answer.** The program checks its torque and writes its speed and torque caps again before it sends
  the next goal, because the power may have been off for a moment.
- **A motor lost its power for a moment.** It holds the place where it is when it comes back. A motor that counts its
  turns has forgotten its position then, so it stays lost until you start the program again.

## Steppers without a position sensor

An open-loop stepper does not measure its position. The controller counts the steps that it sends.

- **The program cannot feel a block.** The count goes on while the motor stands still. These motors get at most 0.3
  radians (17 degrees) per second. Only the camera shows whether something moved.
- **There is no torque limit.** You set the current by hand on the driver board. Set it low.
- **You must give the steps for one turn.** The controller cannot tell this number, and the program refuses to start
  without it. Multiply the full steps of the motor for one turn (usually 200) by the microsteps that are set on its
  driver (1, 2, 4, 8 or 16). For 200 full steps and 16 microsteps, start with `--steps-per-turn 3200`. The number holds
  for all axes. A wrong number is a danger: if you give 3200 for a driver that makes full steps, the motor turns 16 times
  faster than its limit.
- **A stop cancels the motion.** The controller drops the steps that wait, also when the program ends normally.
- **You cannot guide the machine by hand.** The count would be wrong afterward.
- **The zero is where the controller started.** Put the machine in the position where the learning began before you switch it
  on. With a saved model, the program compares the pictures with the first pictures of the learning, and moves nothing until
  they agree. If the machine stands up to 5.7 degrees beside the position, press **Check the start position**, and it goes
  there. If it stands farther away, the program names the motor and the angle. Switch the motors off, turn the machine there
  by hand, and start again.
- **You can confirm the start position yourself** when the pictures cannot tell, for example after the webcam was moved: open
  **Learn**, then **Advanced**, and press **The machine stands in its start position**. Do this only when it stands exactly
  there. The program then believes you, and a wrong answer can make the machine hit something.
- **The machine checks itself for lost steps.** After 10 moves or a long way, it rests for a moment, says so in the window,
  goes to its start position, looks, and comes back. Keep the way there free. **Stop** ends this at once. See
  [motors that count their steps](../methods/lost-steps.md).

The MKS steppers, and servos that turn more than once, also begin their count where they were switched on. The program does
**not** check this for them. Put the machine in the same position each time before you switch it on.

## Number of motors on one port

The program reads all motors every 20 milliseconds. These times were measured on a simulated line, with new far goals for
each motor in each cycle and an adapter that adds 1 millisecond. The motors themselves add a short delay that you can set
in them.

| Motors | Line speed in bits per second | Time |
|---|---|---|
| 16 Feetech | 1,000,000 | 4 ms |
| 16 Feetech | 115,200 | 23 ms, too slow for 20 ms |
| 16 Dynamixel | 4,000,000 | 3 ms |
| 16 Dynamixel | 1,000,000 | 7 ms |
| 1 MKS | 38,400 | 19 ms |
| 3 MKS | 38,400 | 49 ms, too slow for 20 ms |
| 6 MKS | 115,200 | 44 ms, too slow for 20 ms |
| 3 GRBL axes | 115,200 | 5 ms |

When it takes longer than 20 milliseconds, every reaction is later by that time. When reading alone takes longer than 40
milliseconds, the program refuses to start and asks for a higher line speed. Some adapters (with an FTDI chip) hold each
answer back for up to 16 milliseconds. Set their latency timer to 1 millisecond.

## Not tested

- Any real motor, adapter or controller. The simulated ones follow the manuals, and a real one can differ.
- How far a motor turns when its torque comes on under load.
- Whether an open-loop stepper snaps to its nearest step when the controller starts.
- Whether a servo turns evenly when its goal moves on in each cycle.
- A dip of the power that is so short that no answer is missed. The motor may then turn without its speed cap to the last
  goal, which is at most about 0.1 radians away.
- Real USB delays, damaged cables, and electrical noise.
- Real serial ports on Windows. The tests with simulated motors pass on macOS, Linux and Windows.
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
- If the device keeps motions that wait, cancel them in `halt`.

You can also write a [driver plugin](../PLUGINS.md) in any language, without a change to the program.
