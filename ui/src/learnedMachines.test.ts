/** Models that the program learned from simulated machines with exact points: a linkage
 * (`fourbar:0`), a machine with several joints on a motor (`unit-1`) and a hand (`leap`). */

import { Box3, Sphere } from "three";
import { expect, test, vi } from "vitest";
import { frameOf } from "./framing";
import fourbar from "./learnedMachines/fourbar.json?raw";
import leap from "./learnedMachines/leap.json?raw";
import unit from "./learnedMachines/unit-1.json?raw";
import { MachineMesh } from "./machineMesh";
import type { Mechanism } from "./protocol";
import { upOf } from "./upright";

test.each([
  ["a linkage", fourbar],
  ["a machine with shared motors", unit],
  ["a hand", leap],
])("%s as it was learned is drawn, and no part is huge", (_, text) => {
  const model = JSON.parse(text) as Mechanism;
  const complaint = vi.spyOn(console, "error");
  const { radius } = frameOf(model, upOf(model), []);
  const machine = new MachineMesh(model, radius, null);
  machine.place(model.joints.map(() => 0));
  machine.group.updateMatrixWorld(true);
  const size = new Box3().setFromObject(machine.arm.group).getBoundingSphere(new Sphere()).radius;
  expect(size).toBeLessThan(2 * radius);
  expect(complaint).not.toHaveBeenCalled();
  complaint.mockRestore();
});
