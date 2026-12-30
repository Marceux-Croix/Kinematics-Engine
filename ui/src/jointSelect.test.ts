// @vitest-environment happy-dom
import { expect, test } from "vitest";
import { JointSelect, pickable } from "./jointSelect";
import { machine } from "./testHelps";
import { slide } from "./testMachines";

test("a sliding joint has no line to measure from", () => {
  expect(pickable(machine, "turning")).toEqual([0, 1, 2]);
  expect(pickable(slide, "turning").length).toBeLessThan(pickable(slide, "moving").length);
});

test("the choice of the user stays when the model changes", () => {
  const select = new JointSelect("Joint", () => {});
  select.offer(machine, [0, 1, 2], 1);
  expect(select.joint).toBe(1);
  select.pick(2);
  select.offer({ ...machine, joints: machine.joints.map((j) => ({ ...j, name: `${j.name}!` })) }, [0, 1, 2], 0);
  expect(select.joint).toBe(2);
});
