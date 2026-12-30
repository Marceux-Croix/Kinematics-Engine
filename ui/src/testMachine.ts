/** A small machine with two joints, for the tests. */

import type { ArmState, Hello, Joint, Learned, Mechanism, Triple } from "./protocol";

/** Wraps a value as one that the program learned and checked, with no error. */
export const known = <T>(value: T): Learned<T> => ({ value, deviation: 0, status: "verified" });

/** Makes joint number `index` (from 0), which connects link `index` to link `index + 1`, 0.2 units
 * above the parent, with a range from -1.5 to 1.5. */
export function joint(index: number, axis: Triple, kind: "rotating" | "sliding" = "rotating"): Joint {
  return {
    name: `joint ${index + 1}`,
    parent: index,
    child: index + 1,
    kind: known(kind),
    origin: known({ rotation: [0, 0, 0, 1] as const, translation: [0, 0, 0.2] as Triple }) as Joint["origin"],
    axis: known(axis),
    range: known<[number, number]>([-1.5, 1.5]),
  };
}

/** Three links in a chain, with two joints that turn about the y axis. */
export const model: Mechanism = {
  links: ["base", "upper", "fore"].map((name) => ({ name, shape: [[[0, 0, 0], [0, 0, 0.2], 0.02]] })),
  joints: [joint(0, [0, 1, 0]), joint(1, [0, 1, 0])],
};

/** A state report of an unlocked machine that does nothing. */
export const ready: ArmState = {
  type: "state",
  joints: [0],
  goals: [null],
  tip: null,
  motors: [],
  mode: "ready",
  job: null,
  learning: null,
  running: null,
  busy: false,
  bumped: [],
  notice: null,
  skeletons: [],
  draft: null,
  tips: [],
  outputs: [],
  readings: [],
};

/** The first message for a machine that is not learned yet. */
export const fresh: Hello = {
  type: "hello",
  model: null,
  learned: false,
  simulated: true,
  cameras: [],
  measurable: [],
  boxes: [],
  floor: null,
  outputs: [],
  inputs: [],
  sequence: { name: "", model: "", steps: [] },
  saved: [],
  plugins: [],
  problem: null,
  helps: {
    available: false,
    reason: "Learn the machine first.",
    working: false,
    facts: [],
    advice: { kind: "nothing", text: "" },
  },
};
