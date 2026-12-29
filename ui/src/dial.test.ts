import { expect, test } from "vitest";
import { arc, onRing, shareOf } from "./dial";

test("zero is at the top, and positive angles go clockwise", () => {
  expect(onRing(0)).toEqual([20, 5]);
  const [x, y] = onRing(Math.PI / 2);
  expect(x).toBeCloseTo(35);
  expect(y).toBeCloseTo(20);
});

test("a range over half a turn takes the long way", () => {
  expect(arc(-1, 1)).toContain(" 0 0 1 ");
  expect(arc(-2, 2)).toContain(" 0 1 1 ");
});

test("a joint that turns more than once is a whole ring, not an empty one", () => {
  const [, from, to] = /M([\d. ]+)A.* 1 1 ([\d. ]+)$/.exec(arc(-10, 10))!;
  expect(from).not.toBe(to);
});

test("the place between the ends stays inside, also when both ends are equal", () => {
  expect(shareOf(5, [0, 10])).toBe(0.5);
  expect(shareOf(-5, [0, 10])).toBe(0);
  expect(shareOf(3, [1, 1])).toBe(0.5);
});
