/** Small machines of other structures, for the tests: a hand with branches, a loop of
 * four bars, and a slide that carries a wide flat plate, with a motor that moves nothing. */

import type { Joint, Learned, Mechanism, Triple } from "./protocol";
import { joint, known, model } from "./testMachine";

/** The two-joint chain of testMachine.ts. */
export const arm = model;

/** One rigid part of a model. */
type Link = Mechanism["links"][number];

/** Makes a link drawn as one bar from its origin to `to`. */
const bar = (name: string, to: Triple = [0, 0, 0.2]): Link => ({
  name,
  shape: [[[0, 0, 0], to, 0.02]],
});

/** Makes the joint that carries link `child` on link `parent`, at the place `at` in the parent. */
const on = (parent: number, child: number, at: Triple, axis: Triple = [0, 1, 0]): Joint => ({
  ...joint(child - 1, axis),
  parent,
  origin: known({ rotation: [0, 0, 0, 1], translation: at }) as Learned<Joint["origin"]["value"]>,
});

/** Marks each point as learned and checked. */
export const points = (all: Triple[]) => all.map((point) => known(point));

/** Points of a grid in the x and y plane. */
export const grid = (across: number, along: number, z = 0): Triple[] =>
  [0, 1, 2, 3].flatMap((x) =>
    [0, 1, 2, 3].map((y): Triple => [(x * across) / 3, (y * along) / 3, z]),
  );

/** A palm with three fingers, one of them with two parts. */
export const hand: Mechanism = {
  links: [
    bar("base"),
    { ...bar("palm"), points: points(grid(0.2, 0.2, 0.01)) },
    bar("finger 1"),
    bar("finger 2"),
    bar("finger 3"),
    bar("finger 3 tip"),
  ],
  joints: [
    on(0, 1, [0, 0, 0.2]),
    on(1, 2, [0, 0, 0.1]),
    on(1, 3, [0.1, 0, 0.1]),
    on(1, 4, [0.2, 0, 0.1]),
    on(4, 5, [0, 0, 0.2]),
  ],
};

/** Makes a pose at a place, without a turn. */
const at = (translation: Triple) => ({ rotation: [0, 0, 0, 1] as [number, number, number, number], translation });

/** Two cranks and a coupler, whose far end is pinned to the second crank. */
export const fourBar: Mechanism = {
  links: [bar("base"), bar("crank"), bar("coupler", [0.2, 0, 0]), bar("rocker")],
  joints: [
    on(0, 1, [0, 0, 0]),
    { ...on(1, 2, [0, 0, 0.2]), drive: "passive" },
    { ...on(0, 3, [0.2, 0, 0]), drive: "passive" },
  ],
  loops: [{ link_a: 2, pose_a: at([0.2, 0, 0]), link_b: 3, pose_b: at([0, 0, 0.2]), hinged: true }],
};

/** A slide with a plate on it. Motor 2 moves nothing that a camera sees. */
export const slide: Mechanism = {
  links: [bar("base"), { ...bar("table"), points: points(grid(0.3, 0.2)) }],
  joints: [{ ...joint(0, [1, 0, 0], "sliding"), range: known<[number, number]>([0, 0.25]) }],
  motor_notes: { "2": "the cameras see nothing move with it" },
};
