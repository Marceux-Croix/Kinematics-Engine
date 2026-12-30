# Decision 0001: Develop and test on a simulated arm, with swappable devices

**Status:** Accepted (2026-12-28)
**Related:** all milestones in the roadmap; the standing rule "simulation first" (SR-3)

---

## Decision

- All milestones up to learning by watching (M0 to M9) are developed and tested on a simulated arm and simulated
  cameras. No real arm is used until then.
- A new milestone, R1, repeats the checks on a real arm.
- The program reaches motors and cameras through two interfaces in the `device` crate (a package
  of Rust code). The simulator and real hardware are two versions (backends) of the same
  interfaces.
- One option at program start picks the motor backend and one picks the camera backend. They
  change independently.
- Every backend passes one shared set of interface tests.

## Context

A real arm and a real webcam from the first demo (M1) would make every test wait for
hardware. Work on a real arm starts only after everything works in simulation.

## Options considered

- **Real arm from the first demo.** Rejected: tests wait for hardware, run one at a time and have no exact
  true answer to compare with.
- **Simulator with its own test path.** Rejected: the program would work differently in tests than
  on a real arm, so the tests would prove less.

## Consequences

- Tests run in parallel, need no hardware and have exact true answers.
- Problems that the simulator does not imitate appear only with the real arm. Play in gears, friction, lens
  faults and light must be built into the simulator on purpose.

Revisit if a real arm shows that a check that passed in simulation fails on the real arm for a reason that
the simulator could not show.
