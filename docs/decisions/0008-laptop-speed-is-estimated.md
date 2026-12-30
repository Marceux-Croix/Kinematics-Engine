# Decision 0008: Laptop speed is estimated, not measured on two named laptops

**Status:** Accepted (2026-12-28)
**Related:** decisions 0006 and 0007; the laptop speed requirement (P1); the accurate learning milestone (M2)

---

## Decision

The requirement that the program runs well on a laptop passes when an estimate shows that the speed and
memory targets hold on an ordinary laptop. The estimate comes from timed runs on a server
that is limited to 4 processors and 16 GB of memory. The targets themselves stay.

## Context

The requirement named two reference laptops: one with a 6 GB graphics card and 16 GB of memory, and a base Apple
Silicon Mac with 16 GB. The present point follower uses no graphics card.

## Options considered

- **Measure on the two laptops.** Not chosen: an estimate from timed runs answers the question.
- **Drop the speed limit.** Not chosen: a slow program fails its purpose, which is to work with a
  normal computer and a webcam.
- **Estimate from a limited server.** Chosen.

## Consequences

- The time that the simulator needs to draw pictures is measured and left out, because a real
  camera does not need it. The time that the arm needs for its moves counts.
- Every quoted laptop figure says that it is an estimate, and from which runs.
