import { expect, test } from "vitest";
import { arrange } from "./stage";

test("the pictures have the large place until there is a model", () => {
  expect(arrange(2, false, null)).toEqual([0, 1]);
  expect(arrange(2, true, null)).toEqual(["model", 0, 1]);
});

test("the user can enlarge another view", () => {
  expect(arrange(2, true, 1)).toEqual([1, "model", 0]);
});

test("a chosen view that is gone is forgotten", () => {
  expect(arrange(1, false, "model")).toEqual([0]);
  expect(arrange(0, false, 1)).toEqual([]);
});

test("a draft stands after the pictures until the machine is learned", () => {
  expect(arrange(2, false, null, true)).toEqual([0, 1, "model"]);
  expect(arrange(2, false, "model", true)).toEqual(["model", 0, 1]);
  expect(arrange(2, true, null, true)).toEqual(["model", 0, 1]);
});
