import { expect, test } from "vitest";
import { radiiOf, shellOf } from "./linkShape";
import type { Triple } from "./protocol";
import { grid, points } from "./testMachines";

const link = (all: Triple[]) => ({ name: "part", shape: [], points: points(all) });
const size = (corners: ReturnType<typeof shellOf>, axis: "x" | "y" | "z") => {
  const values = corners!.map((corner) => corner[axis]);
  return Math.max(...values) - Math.min(...values);
};

/** Points around a thin rod. */
const rod = Array.from({ length: 40 }, (_, n): Triple => [
  0.02 * Math.cos(n * 2.4),
  0.02 * Math.sin(n * 2.4),
  (0.4 * n) / 39,
]);

test("a long thin part keeps its bar", () => {
  expect(shellOf(link(rod))).toBeNull();
});

test("a bar that is wider than long gets a usual thickness, a long one keeps its own", () => {
  const bar = (length: number, radius: number) => ({
    name: "part",
    shape: [[[0, 0, 0], [0, 0, length], radius]] as [Triple, Triple, number][],
  });
  const all = [bar(0.05, 0.14), bar(0.2, 0.02), bar(0.2, 0.03), bar(0.5, 0.1), bar(0.03, 0.02)];
  expect(radiiOf([{ name: "base", shape: [] }, ...all]).flat()).toEqual([0.06, 0.02, 0.03, 0.1, 0.02]);
  expect(radiiOf([])).toEqual([]);
});

test("a few loose points beside a rod do not make it wide", () => {
  const loose: Triple[] = [[0.11, 0, 0.2], [-0.11, 0, 0.2]];
  const thick = rod.map(([x, y, z]): Triple => [x * 2, y * 2, z]);
  expect(shellOf(link([...thick, ...loose]))).toBeNull();
});

test("a part with too few points, or none, keeps its bar", () => {
  expect(shellOf(link(grid(0.2, 0.2).slice(0, 7)))).toBeNull();
  expect(shellOf({ name: "part", shape: [] })).toBeNull();
});

test("a wide flat part is a thin plate, with no invented side", () => {
  const corners = shellOf(link(grid(0.3, 0.2)))!;
  expect(size(corners, "x")).toBeCloseTo(0.3, 2);
  expect(size(corners, "y")).toBeCloseTo(0.2, 2);
  expect(size(corners, "z")).toBeGreaterThan(0);
  expect(size(corners, "z")).toBeLessThan(0.02);
});

test("one bad point far away does not make a huge part", () => {
  const corners = shellOf(link([...grid(0.3, 0.2), [5, 5, 5]]))!;
  expect(size(corners, "x")).toBeLessThan(0.32);
});

test("a point that is not known does not count", () => {
  const all = points(grid(0.3, 0.2).slice(0, 8));
  all[0] = { ...all[0]!, status: "unknown" };
  expect(shellOf({ name: "part", shape: [], points: all })).toBeNull();
});
