# Learning an arm on a sliding rail (2026-12-30)

The trials are not finished. This page states their settings before the results.

## Conditions

Each run uses the trial program of [the sliding parts page](m4-sliding-parts.md), with the neural tracker.

- Machines: the SO-101 and the CR10 on a straight rail (`so101+rail`, `cr10+rail`, built in `crates/sim/src/rail.rs`).
- The first motor slides the carriage with the whole arm. One radian of this motor moves it by 5% of the length of
  the bare arm (about 0.02 m for the SO-101). The carriage can go 40% of this length to each side.
- Test run numbers: 1001 and 1002.
- One simulated cheap webcam (noise, blur and unstable focus) at direction 20 degrees around the machine, 25 degrees
  up, two machine lengths away, with a view angle of 55 degrees. The rail runs 32 degrees from its line of sight.
- Each machine and test run number runs once with this webcam, and once with a second one 60 degrees farther around.
- 8 runs in total. All of them are reported.
