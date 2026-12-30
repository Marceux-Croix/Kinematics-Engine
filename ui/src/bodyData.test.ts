import { expect, test } from "vitest";
import { hasUnseen, isBody } from "./bodyData";
import type { Body } from "./protocol";
import { block, withBody } from "./testBody";

test("a shape that fits together can be drawn", () => {
  expect(isBody(block())).toBe(true);
});

test.each<[string, unknown]>([
  ["no body", undefined],
  ["null", null],
  ["no triangles", { ...block(), triangles: [], seen: [] }],
  ["an index past the end", { ...block(), triangles: [[0, 1, 8]], seen: [true] }],
  ["a negative index", { ...block(), triangles: [[0, 1, -1]], seen: [true] }],
  ["an index that is not whole", { ...block(), triangles: [[0, 1, 1.5]], seen: [true] }],
  ["a triangle of two corners", { ...block(), triangles: [[0, 1]], seen: [true] }],
  ["lengths that differ", { ...block(), seen: [true] }],
  ["a corner of two numbers", { ...block(), corners: block().corners.map(() => [0, 0]) }],
  ["a corner that is not a number", { ...block(), corners: block().corners.map(() => [0, 0, null]) }],
  ["a missing list", { corners: block().corners }],
])("%s cannot be drawn", (_, body) => {
  expect(isBody(body as Body)).toBe(false);
});

test("only a drawn shape with an unseen side needs the explanation", () => {
  expect(hasUnseen(null)).toBe(false);
  expect(hasUnseen(withBody(undefined))).toBe(false);
  expect(hasUnseen(withBody(block()))).toBe(true);
  expect(hasUnseen(withBody({ ...block(), seen: block().seen.map(() => true) }))).toBe(false);
  expect(hasUnseen(withBody({ ...block(), seen: [false] }))).toBe(false);
});
