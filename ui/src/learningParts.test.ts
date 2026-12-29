import { expect, test } from "vitest";
import { learningParts } from "./learningParts";

const states = (share: number) => learningParts(share, 6).map(({ state }) => state);

test("each part starts when the one before it is done", () => {
  expect(states(0)).toEqual(["now", "next", "next"]);
  expect(states(0.6)).toEqual(["done", "now", "next"]);
  expect(states(0.65)).toEqual(["done", "done", "now"]);
  expect(states(1)).toEqual(["done", "done", "done"]);
});

test.each([0, 1, 5])("names the joint that it feels now, after %i joints", (index) => {
  const [, , ends] = learningParts(0.65 + (1 - 0.65) * (index / 6), 6);
  expect(ends!.words).toContain(`Joint ${index + 1} of 6.`);
});

test("works with any number of joints", () => {
  expect(learningParts(0.9, 1)[2]!.words).toContain("Joint 1 of 1.");
  expect(learningParts(0.9, 0)[2]!.words).not.toContain("Joint");
});
