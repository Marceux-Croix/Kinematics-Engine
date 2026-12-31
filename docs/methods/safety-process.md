# The safety process

A small separate part of the program is the only one that talks to the motors, so that it can stop the machine when
anything goes wrong. It runs as its own **process** (a program that runs by itself), so it still runs if the rest stops
or has an error.

```mermaid
flowchart LR
  A[Main program] -->|goals| B[Safety process]
  B -->|goals in limits| C[Motors]
  C -->|position, load, heat| B
  B -->|state| A
```

It is a program and not a certified safety device. It does not replace an emergency stop switch.

## Modes

The motors are always in one of four modes. Each row is one mode.

| Mode | The motors | How to get there |
|---|---|---|
| Locked | get no new goals | At the start, and after guiding by hand |
| Ready | follow goals | You confirm that the area is clear |
| Guiding | follow your hand | You start guiding by hand |
| Stopped | hold the position where they are, with 60% of their torque (turning force) | A stop. You must confirm again that the area is clear |

## Limits

**In:** the goal for each motor, and what each motor reports. **Out:** a goal inside the limits, or a stop.

The process checks these values in every cycle of 20 milliseconds. Each row is one limit and what happens when it is
reached.

| Limit | Value | What happens |
|---|---|---|
| Speed of simulated motors | 57 degrees (1.0 radians) per second | The motor goes no faster |
| Speed of real motors | 29 degrees (0.5 radians) per second. A motor that only counts its steps: 17 degrees (0.3 radians) per second | The motor goes no faster |
| Torque while moving | 80% of the full torque. A motor that only counts its steps: 50% | The motor pushes no harder |
| Goal | at most 34 degrees (0.6 radians) from the present position, and inside the motor's range | The goal is cut to this |
| Load | 70% of the full torque | Stop: "Motor ... pushes too hard. Something may block it." |
| Temperature | 60 degrees Celsius | Stop: "Motor ... is too hot. Let it cool." |
| No progress | the motor is more than 2.9 degrees (0.05 radians) from its goal and does not move 0.26 degrees (0.0045 radians) within 12 cycles (0.24 seconds) | Stop: "Motor ... does not reach its goal." |
| Reading | the motor gives no position | Stop: "Motor ... does not say where it is." |
| Silence of the main program | 0.1 seconds, while a motor moves or an output is on | Stop: "The main program stopped answering." |

A single wrong reading of a motor or an input does not stop the machine. Two bad readings in a row do.

A motor counts as moving when it turns faster than 1.1 degrees (0.02 radians) per second. For a motor that reports no speed, the
process calculates the speed from its positions. While the machine stands still and no output is on, silence of the main program does nothing. The motors keep their last
goal.

The main program can ask for lower limits of speed and torque, for example while it
[feels for the ends](joint-ends.md). It can never go above the values in the table.

**Files:** `crates/safety/src/guard.rs`, `crates/safety/src/limits.rs`, `crates/safety/src/stall.rs`,
`crates/safety/src/pace.rs`

## Stop

The machine stops and holds in these cases.

These events also stop the machine:

- You press stop: "Stop was pressed."
- The main program ends: "The main program ended."
- A request cannot be carried out, for example a goal for a motor that does not exist. A line that is not a request at
  all is ignored.
- An input leaves its safe range: "Input ... is outside its safe range." If it gives no value: "Input ... gives no
  value."

On a stop, the process turns all outputs to their safe value. Each motor holds the position where it is. The motors stay
on because an arm without power would fall.

**Files:** `crates/safety/src/guard.rs`, `crates/safety/src/main.rs`

## Follow a hand

In this mode you can push the arm, and it stays where you leave it.

**Problem.** A motor that holds its position pushes against your hand. A motor without power lets the arm fall.

**In:** the distance between the position that the motor holds and the position where it is. **Out:** a new position to
hold.

1. At the start, the process waits 15 cycles (0.3 seconds). It measures how far each joint hangs down under the weight
   of the arm.
2. When a joint is pushed more than 0.9 degrees (0.015 radians) farther than this, the held position moves along with
   it.
3. When you let go, the joint stays there.

Guiding starts only when the machine is ready and stands still. The motors use at most 40% of their torque, so that you
can overcome them. If a joint moves faster than 92 degrees (1.6 radians)
per second, the process stops the machine: "The machine moved too fast in your hand."

**File:** `crates/safety/src/hand.rs`

## Inputs and outputs

The process also controls switched devices and sensors.

An output is something that the machine switches or sets, such as a heater. An input is a measured value, such as a
temperature.

- The process cuts each output value to its allowed range, and sends it no more often than the device allows.
- It turns outputs to their safe value on a stop, while you guide the machine by hand, and at the end of the program.
- It reads each input at the input's own rate, and checks its safe range.

**Files:** `crates/safety/src/outputs.rs`, `crates/safety/src/inputs.rs`

## Messages between the processes

The two processes talk in text lines.

The main program and the safety process send each other lines of text in the JSON format. The device drivers are opened
only here, so no other part of the program can move a motor.

**Files:** `crates/safety/src/messages.rs`, `crates/safety/src/client.rs`, `crates/safety/src/main.rs`

Next: [the simulator](simulator.md).
