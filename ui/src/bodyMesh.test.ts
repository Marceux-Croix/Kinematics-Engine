/** How the machine with a solid shape is drawn, framed and picked. */

import { type Mesh, type MeshStandardMaterial, Raycaster, Vector3 } from "three";
import { expect, test } from "vitest";
import { frameOf } from "./framing";
import { MachineMesh } from "./machineMesh";
import { block, withBody } from "./testBody";
import { model } from "./testMachine";

const meshes = (arm: MachineMesh["arm"], link: number) =>
  arm.group.children[link]!.children as Mesh[];
const materials = (mesh: Mesh) => [mesh.material].flat() as MeshStandardMaterial[];

test("a part with a body is drawn as that surface, with pale unseen sides", () => {
  const machine = new MachineMesh(withBody(block()), 0.3, null);
  const [mesh, ...more] = meshes(machine.arm, 1);
  expect(more).toEqual([]);
  expect(mesh!.geometry.groups.length).toBe(2);
  const [dark, pale] = materials(mesh!);
  expect(pale!.color.r).toBeGreaterThan(dark!.color.r);
  expect(meshes(machine.arm, 0)[0]!.geometry.type).toBe("CapsuleGeometry");
  // The ghost has one color, and the same triangles.
  const [ghost] = meshes(machine.ghost!, 1);
  expect(materials(ghost!).length).toBe(1);
  expect(ghost!.geometry).toBe(mesh!.geometry);
  machine.dispose();
});

test("both colors of a picked part glow, and it is found under the pointer", () => {
  const machine = new MachineMesh(withBody(block()), 0.3, null);
  machine.place([0, 0]);
  machine.group.updateMatrixWorld(true);
  const ray = new Raycaster(new Vector3(0.05, -1, 0.3), new Vector3(0, 1, 0));
  const hit = ray.intersectObject(machine.arm.group)[0]!;
  expect(machine.arm.linkOf(hit.object)).toBe(1);
  machine.arm.highlight(1);
  for (const material of materials(meshes(machine.arm, 1)[0]!)) {
    expect(material.emissive.getHex()).not.toBe(0);
  }
});

test("a joint that is not known keeps its own colors on a body", () => {
  const unsure = withBody(block());
  unsure.joints = [
    { ...unsure.joints[0]!, axis: { ...unsure.joints[0]!.axis, status: "unknown" } },
    unsure.joints[1]!,
  ];
  const machine = new MachineMesh(unsure, 0.3, null);
  for (const material of materials(meshes(machine.arm, 1)[0]!)) {
    expect(material.transparent).toBe(true);
    expect(material.opacity).toBe(0.45);
  }
});

test("a body that does not fit together leaves the bars", () => {
  const machine = new MachineMesh(withBody({ ...block(), seen: [] }), 0.3, null);
  expect(meshes(machine.arm, 1)[0]!.geometry.type).toBe("CapsuleGeometry");
});

test("the view takes in a body that reaches past the bars", () => {
  const up = new Vector3(0, 0, 1);
  const bars = frameOf(model, up, [0, 0]);
  const wide = frameOf(withBody(block([1, 0.1, 0.2])), up, [0, 0]);
  expect(wide.radius).toBeGreaterThan(bars.radius);
  expect(wide.center.x).toBeGreaterThan(0.4);
});
