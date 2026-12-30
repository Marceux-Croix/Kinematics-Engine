# Decision 0009: The program never asks what kind of machine it is learning

**Status:** Accepted (2026-12-29)
**Related:** the standing rules on any arm (SR-2) and no machine types (SR-4); decision 0007; milestones M4 to M7

---

## Decision

1. **No machine types.** You never select what kind of machine is connected and never describe how
   it is built. The program holds no library of machine types and does not sort a machine into one.
   It must find how the machine is built from what the motors do and what the cameras see.
2. **Any output and any input, in the different-machine milestone (M4).** The program's hardware interface grows from motors and
   cameras to anything that moves, acts or sends something out, and any sensor that the machine
   already has. This happens before the plugin (add-on) interface is declared stable.
3. **The add-on check is one command.**
   One command makes a working plugin from the template, with its test and sample data.
4. **The different machine, the four-bar ring and the robot hand milestones (M4, M5, M6) follow**
   driving and teaching (M3.1).

## Context

The goal, not yet reached, is a program that learns a powered machine that nobody described to it, as a baby learns
its body. A list of machine types would fail on the first machine that is not on it.

Tested so far, all in simulation: robot arms work (all six joints in 8 of 10 runs at a recommended webcam position).
Closed rings of four bars gave an answer in 22 of 40 runs. A robot hand is not reliable. Sliding parts do not
work. No real machine has been driven.

## Options considered

- **Separate modes for arms, hands, closed rings of bars and machines with sliding parts.** Not chosen: you would have to
  know and select the type.
- **Guess the type first, then use a method for that type.** Not chosen: it is the same library,
  hidden.
- **One method for all machines, which finds how each is built.** Chosen.

## Consequences

- The later milestones name test machines, not modes of the program. A humanoid upper body and a small simulated
  machine with sliding parts are more test machines of the same kind.
- The calculation assumes today that each motor turns one rotating joint. That is an assumption
  about the type of machine, so the different-machine milestone removes it: it handles sliding joints, a motor that moves nothing
  that a camera can see, two motors on one joint, and one motor that moves several parts.
- A driver (the code for one family of motors) still knows how to talk to its motors. It says
  nothing about the machine.
- The program may use a fact that the devices report, for example that an output is a heater.
