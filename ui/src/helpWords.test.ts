import { expect, test } from "vitest";
import { adviceButton, factTitle, jointName } from "./helpWords";
import { machine } from "./testHelps";

test("joints are counted from 1", () => {
  expect(jointName(machine, 2)).toBe("joint 3");
  expect(jointName(null, 0)).toBe("joint 1");
});

test("each fact and advice has its words", () => {
  const base = { id: 1, status: "used", text: "" } as const;
  expect(factTitle({ ...base, kind: "length", joints: [0, 1], millimeters: 120, error: 1 }, machine)).toBe(
    "Distance from joint 1 to joint 2: 120\u00a0mm",
  );
  expect(
    factTitle({ ...base, kind: "relation", joints: [1, 2], relation: "right_angle", tolerance: null }, machine),
  ).toBe("Axes of joint 2 and joint 3 are at a right angle");
  expect(factTitle({ ...base, kind: "mark", joint: 2, touches: 1, error: 1 }, machine)).toBe(
    "Mark for joint 3: 1 touch",
  );
  expect(adviceButton({ kind: "nothing", text: "" }, machine)).toBeNull();
  expect(adviceButton({ kind: "look_at_joint", joint: 2, text: "" }, machine)).toBe("Look again at joint 3");
});
