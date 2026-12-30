import { expect, test } from "vitest";
import { JointMarks } from "./jointMarks";
import { machine } from "./testHelps";

test("one joint has its axis, and two also the distance to measure", () => {
  const marks = new JointMarks();
  marks.show(machine, [0], [], 0.3);
  expect(marks.group.children).toHaveLength(1);
  marks.show(machine, [0, 1], [0, 0], 0.3);
  expect(marks.group.children).toHaveLength(5);
  marks.show(null, [0], [], 0.3);
  expect(marks.group.children).toHaveLength(0);
});
