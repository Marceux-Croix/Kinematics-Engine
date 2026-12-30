import { Vector3 } from "three";
import { expect, test } from "vitest";
import { axisGap } from "./axisGap";

const line = (at: [number, number, number], along: [number, number, number]) => ({
  at: new Vector3(...at),
  along: new Vector3(...along),
});

test("crossed lines are measured square to both", () => {
  const [a, b] = axisGap(line([0, 0, 0], [1, 0, 0]), line([2, 0, 1], [0, 1, 0]));
  expect(a.toArray()).toEqual([2, 0, 0]);
  expect(b.toArray()).toEqual([2, 0, 1]);
});

test("parallel lines are measured at the second joint", () => {
  const [a, b] = axisGap(line([0, 0, 0], [0, 1, 0]), line([0, 3, 2], [0, 2, 0]));
  expect(a.toArray()).toEqual([0, 3, 0]);
  expect(b.toArray()).toEqual([0, 3, 2]);
});
