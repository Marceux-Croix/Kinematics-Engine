# Decision 0005: Small parts of our own before large outside ones

**Status:** Accepted (2026-12-28)
**Related:** the first milestones (M0 to M3.1); `docs/DESIGN.md`, "Outside software"

---

## Decision

The design planned to reuse four outside programs. For now, the project builds its own small versions. Each row is
one part.

| Planned in the design | Built | Where |
|---|---|---|
| MuJoCo, a physics simulator | A small simulator that draws pictures by ray casting | `crates/sim` |
| apex-solver, a general calculation library | A calculation made for this one problem | `crates/estimator` |
| TAPNext++, a neural network that follows points | A point follower without a neural network | `crates/vision` |
| Tauri, a desktop app window | A browser page that the program serves to this computer only | `crates/workbench`, `ui` |

Each one is behind an interface, so the outside part can replace it.

## Context

The first milestones need only a small part of each outside library, so no large download or graphics
card is needed.

## Options considered

- **Wait until the outside parts are available.** Rejected: it stops every later milestone.
- **Use the outside parts for the calculation and the simulator.** Rejected for now: the parts that
  this project needs are small, and the tests need nothing installed.

## Consequences

- The program installs and learns with no network, no Python and no graphics card.
- The calculation is not compared with Ceres, a widely used calculation library. It is checked
  against known true answers.
- Contact and tendons (cords that move a hand) need a better simulator. Bring in MuJoCo for the
  closed-ring or robot hand milestones (M5 or M6).
- Real video can be too hard for the own point follower. Decision 0010 replaces
  it with LocoTrack.
