# Decision 0004: What counts as free space

**Status:** Accepted (2026-12-28)
**Related:** the full app milestone (M3); requirements that the arm does not hit anything (L7, K2);
`crates/workbench/src/knowledge.rs`

---

## Decision

The arm only goes where it has already been able to go, so that it does not hit things that the cameras cannot
measure.

- Each joint (a place where two parts move against each other) moves only inside the range that it has visited.
- Everything below the lowest place that the arm has reached counts as blocked.
- You can mark boxes as blocked. The program calculates collisions between the arm's own parts.
- Space at the side of the arm that no part has visited does not count as blocked.

## Context

The design says that unexplored space counts as blocked. The cameras see no depth, so the program
cannot see the table or an object until the program can handle objects (milestone M8).

## Options considered

- **Block all space that no part has passed through.** Rejected: after learning, the arm has passed
  through a small part of its space, and nearly every target would be refused.
- **Ask you for the table height.** Rejected: it is a setting that you would have to type.

## Consequences

- Once the arm has learned, it cannot be sent into the table.
- Low places that are free stay out of reach until the arm has been there.
- An object at the side needs a box from you until the cameras can find objects.

Revisit in the object handling milestone, when the cameras find objects and surfaces.
