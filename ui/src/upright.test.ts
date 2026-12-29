import { expect, test } from "vitest";
import type { Mechanism } from "./protocol";
import { known, model } from "./testMachine";
import { directions, upOf } from "./upright";

const seenBy = (rotation: [number, number, number, number]): Mechanism => ({
  ...model,
  cameras: [{ pose: known({ rotation, translation: [0, 1, 0] }) }],
});

test("without a camera, the axis of the frame is up", () => {
  expect(upOf(model).toArray()).toEqual([0, 0, 1]);
});

test("a camera that sees the frame upside down turns the view", () => {
  // Measured in a run on the simulated webcams: the machine stood in the frame head down.
  const down = seenBy([0.539, 0.001, 0, 0.8423]);
  expect(upOf(down).toArray()).toEqual([0, 0, -1]);
});

test("directions are as before when the frame is upright", () => {
  const { left, forward, up, right } = directions(upOf(model));
  expect([forward, left, right, up]).toEqual([[1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1]]);
});

test("up is up on the screen when the frame is upside down", () => {
  const { left, forward, up } = directions(upOf(seenBy([0.539, 0.001, 0, 0.8423])));
  expect([forward, left, up]).toEqual([[1, 0, 0], [0, -1, 0], [0, 0, -1]]);
});
