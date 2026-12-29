import { expect, test } from "vitest";
import { known, joint } from "./testMachine";
import { jointUnit, write } from "./units";

test("a turning joint is shown in degrees, with a true minus", () => {
  const unit = jointUnit(joint(0, [0, 0, 1]), undefined);
  expect(write(unit, -Math.PI / 2)).toBe("\u221290\u00b0");
  expect(write(unit, 0.1, 1)).toBe("5.7\u00b0");
  expect(write(unit, -0.0001)).toBe("0\u00b0");
});

test("a sliding joint is a length, in millimeters only after the user gave a size", () => {
  const slider = { ...joint(0, [1, 0, 0]), kind: known("sliding" as const) };
  expect(write(jointUnit(slider, undefined), 0.25)).toBe("0.25 units");
  expect(write(jointUnit(slider, 400), 0.25)).toBe("100 mm");
});
