import { expect, test } from "vitest";
import { within } from "./gripForm";

test("a rounded end goes back into the range, and a wrong one does not", () => {
  expect(within(1.503, -1.5, 1.5)).toBe(1.5);
  expect(within(-1.503, -1.5, 1.5)).toBe(-1.5);
  expect(within(0.4, -1.5, 1.5)).toBe(0.4);
  expect(within(3, -1.5, 1.5)).toBe(3);
});
