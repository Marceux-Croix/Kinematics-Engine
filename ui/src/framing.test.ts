import { expect, test } from "vitest";
import { Vector3 } from "three";
import { frameOf } from "./framing";
import type { Mechanism } from "./protocol";
import { model } from "./testMachine";

const UP = new Vector3(0, 0, 1);

test("finds the middle, the size and the lowest place", () => {
  const { center, radius, lowest } = frameOf(model, UP, [0, 0]);
  expect(center.z).toBeCloseTo(0.3);
  expect(radius).toBeGreaterThan(0.3);
  expect(lowest).toBeCloseTo(-0.02);
});

test("a machine that is a thousand times larger has a view a thousand times larger", () => {
  const large: Mechanism = structuredClone(model);
  for (const { shape } of large.links) shape[0] = [[0, 0, 0], [0, 0, 200], 20];
  for (const { origin } of large.joints) origin.value.translation = [0, 0, 200];
  expect(frameOf(large, UP, []).radius / frameOf(model, UP, []).radius).toBeCloseTo(1000);
});

test("a machine without shapes still has a view", () => {
  expect(frameOf({ links: [{ name: "base", shape: [] }], joints: [] }, UP, []).radius).toBeGreaterThan(0);
});

test("one frame can hold several poses", () => {
  const upright = frameOf(model, UP, [0, 0]);
  const both = frameOf(model, UP, [0, 0], [Math.PI, 0]);
  expect(both.lowest).toBeLessThan(upright.lowest);
  expect(both.radius).toBeGreaterThan(upright.radius);
});

test("the lowest place follows the direction that is up", () => {
  expect(frameOf(model, new Vector3(0, 0, -1), [0, 0]).lowest).toBeCloseTo(-0.62);
});
