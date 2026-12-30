import { Vector3 } from "three";
import { expect, test } from "vitest";
import { bodyGeometry } from "./bodyGeometry";
import { block } from "./testBody";

test("the seen and the unseen triangles stand in groups of their own", () => {
  const geometry = bodyGeometry(block())!;
  expect(geometry.getAttribute("position").count).toBe(36);
  expect(geometry.groups).toEqual([
    { start: 0, count: 30, materialIndex: 0 },
    { start: 30, count: 6, materialIndex: 1 },
  ]);
  // The unseen triangles are the top of the block.
  const position = geometry.getAttribute("position");
  for (let n = 30; n < 36; n++) expect(position.getZ(n)).toBeCloseTo(0.2, 6);
});

test("a sharp edge stays sharp, and the normals point out", () => {
  const geometry = bodyGeometry(block())!;
  const position = geometry.getAttribute("position");
  const normal = geometry.getAttribute("normal");
  const middle = new Vector3(0.05, 0.05, 0.1);
  for (let n = 0; n < position.count; n++) {
    const way = new Vector3().fromBufferAttribute(normal, n);
    // Along one axis: no mix with the side around the edge.
    expect(Math.max(...way.toArray().map(Math.abs))).toBeCloseTo(1, 6);
    expect(way.dot(new Vector3().fromBufferAttribute(position, n).sub(middle))).toBeGreaterThan(0);
  }
});

test("a flat bend is smoothed", () => {
  const geometry = bodyGeometry({
    corners: [[0, 0, 0], [1, 0, 0], [0, 1, 0], [-1, 0, 0.2]],
    triangles: [[0, 1, 2], [0, 2, 3]],
    seen: [true, true],
    capsules: [],
  })!;
  const normal = geometry.getAttribute("normal");
  expect(normal.getX(0)).toBeGreaterThan(0.01);
  expect(normal.getX(0)).toBeCloseTo(normal.getX(3), 6);
});

test("bad data gives no surface", () => {
  expect(bodyGeometry(undefined)).toBeNull();
  expect(bodyGeometry({ ...block(), seen: [] })).toBeNull();
});
