# Decision 0006: Milestones pass on simulated or downloaded video

**Status:** Accepted (2026-12-28)
**Related:** decision 0001; the first feasibility milestone (M0); `docs/trials/scene-trial.md`

---

## Decision

The three 30-second test video clips may be simulated, or downloaded video of a real arm. The same holds
for every milestone before the real arm (M0 to M9). Real webcams come at the end, in the real arm
milestone (R1).

The simulated clips must show an arm with the real robot's shape, without added marks.

## Context

The first milestone asked for "three real 30-second clips". Decision 0001 already says that milestones pass or fail
in simulation. The first simulated clips showed an arm covered with
marks. It did not look like a robot arm, and the marks act as dots that are easy to follow, so
those clips do not count.

## Options considered

- **Film a real arm.** Not chosen: milestones before the real arm milestone use simulated or downloaded video.
- **Clips of the arm with marks.** Not chosen: the result says nothing about a real arm.
- **Clips of arms with their makers' shapes, and a public recording of a real arm.** Chosen. The
  recording also shows whether the simulation is too easy.

## Consequences

- The limit stays: at least 95% of the followed points on the right part.
- `crates/learner/tests/clips.rs` holds the simulated clips.
- The check is repeated later with a real camera. If points slip there, this decision does not excuse it.
