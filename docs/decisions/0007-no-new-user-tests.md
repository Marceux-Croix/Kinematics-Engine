# Decision 0007: No milestone waits for a test with a new user

**Status:** Accepted (2026-12-28)
**Related:** decision 0006; requirements for a simple first run (U1) and motion sequences (K5); milestones M3 and M3.1

---

## Decision

Two requirements no longer need a test with a person who has never seen the program. What they
measure stays:

- **Simple first run:** from plugging in to a learned arm in at most 5 clicks.
- **Motion sequences:** a 5-step sequence (a list of movement steps) can be built, saved, edited and repeated in
  the window, and each step reaches its target within 2% of the arm's length when stretched out.

## Context

Both checks named a new user who works without a manual or help. Such a test cannot run in
simulation.

## Options considered

- **Keep the condition.** Not chosen: it cannot be checked in simulation.
- **Remove the person and keep the measured part.** Chosen.

## Consequences

- It is not tested whether a new user understands the screens.
