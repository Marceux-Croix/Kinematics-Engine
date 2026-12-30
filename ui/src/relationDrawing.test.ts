// @vitest-environment happy-dom
import { expect, test } from "vitest";
import { relationDrawing } from "./relationDrawing";

test("each relation has its own drawing, hidden from a screen reader", () => {
  const drawings = (["parallel", "right_angle", "meeting"] as const).map(relationDrawing);
  expect(new Set(drawings.map((each) => each.innerHTML)).size).toBe(3);
  expect(drawings[0]!.getAttribute("aria-hidden")).toBe("true");
});
