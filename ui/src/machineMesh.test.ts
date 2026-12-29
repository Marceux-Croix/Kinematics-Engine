/** Every structure is drawn, and follows the positions that the program sends. */

import { Box3, Matrix4, Mesh, Vector3 } from "three";
import { ConvexGeometry } from "three/addons/geometries/ConvexGeometry.js";
import { describe, expect, test, vi } from "vitest";
import { MachineMesh } from "./machineMesh";
import type { Mechanism } from "./protocol";
import { arm, fourBar, hand, slide } from "./testMachines";

const meshes = (machine: MachineMesh, link: number) =>
  machine.arm.group.children[link]!.children as Mesh[];
const kind = (machine: MachineMesh, link: number) => meshes(machine, link)[0]!.geometry.type;

describe.each<[string, Mechanism]>([
  ["an arm", arm],
  ["a hand with branches", hand],
  ["a loop of four bars", fourBar],
  ["a slide with a plate", slide],
])("%s", (_, model) => {
  test("is drawn as a model and as a draft, without a complaint", () => {
    const complaint = vi.spyOn(console, "error");
    for (const draftAt of [null, new Matrix4()]) {
      const machine = new MachineMesh(model, 0.3, draftAt);
      machine.place(model.joints.map(() => 0.1));
      expect(machine.arm.group.children.length).toBe(model.links.length);
      expect(machine.ghost === null).toBe(draftAt !== null);
      machine.dispose();
    }
    expect(complaint).not.toHaveBeenCalled();
    complaint.mockRestore();
  });
});

test("only a part that is wide is drawn as the shell of its points", () => {
  const machine = new MachineMesh(hand, 0.3, null);
  expect(meshes(machine, 1)[0]!.geometry).toBeInstanceOf(ConvexGeometry);
  expect(kind(machine, 2)).toBe("CapsuleGeometry");
  // The bars of the model, which plans use, stay as they are.
  expect(hand.links[1]!.shape.length).toBe(1);
});

test("the pin of a loop is marked on the link that carries it", () => {
  const machine = new MachineMesh(fourBar, 0.3, null);
  const pins = machine.group.getObjectByName("pins")!;
  machine.place([0, 0, 0]);
  expect(pins.children[0]!.position.distanceTo(new Vector3(0.2, 0, 0.2))).toBeLessThan(1e-9);
  // The program solves the passive joints: the pin follows what it sends.
  machine.place([0.5, -0.5, 0.5]);
  expect(pins.children[0]!.position.x).toBeCloseTo(0.2 + 0.2 * Math.sin(0.5), 6);
});

test("a draft shows the track of a slide, and no ring of a turn", () => {
  const turning = new MachineMesh(arm, 0.3, new Matrix4());
  expect(turning.rings.group.children.length).toBe(0);
  const sliding = new MachineMesh(slide, 0.3, new Matrix4());
  sliding.place([0]);
  expect(sliding.rings.group.children.length).toBe(1);
  const track = sliding.rings.group.children[0]!.children[0] as Mesh;
  const box = new Box3().setFromObject(track);
  expect(box.max.x - box.min.x).toBeCloseTo(0.25, 2);
});
