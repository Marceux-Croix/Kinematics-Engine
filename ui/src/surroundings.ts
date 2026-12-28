/** Shows the lowest known place and the boxes that the arm stays away from. */

import {
  BoxGeometry,
  DoubleSide,
  Group,
  Mesh,
  MeshBasicMaterial,
  PlaneGeometry,
  Vector3,
} from "three";
import type { Hello } from "./protocol";

const FLOOR_SIDE = 1.2;

export class SurroundingsMesh {
  readonly group = new Group();

  show({ floor, boxes }: Pick<Hello, "floor" | "boxes">): void {
    for (const mesh of this.group.children as Mesh<BoxGeometry, MeshBasicMaterial>[]) {
      mesh.geometry.dispose();
      mesh.material.dispose();
    }
    this.group.clear();
    if (floor !== null) {
      const color = { color: 0x7d878e, transparent: true, opacity: 0.18, side: DoubleSide };
      const plane = new Mesh(
        new PlaneGeometry(FLOOR_SIDE, FLOOR_SIDE),
        new MeshBasicMaterial({ ...color, depthWrite: false }),
      );
      plane.position.z = floor;
      this.group.add(plane);
    }
    for (const [a, b] of boxes) {
      const [from, to] = [new Vector3(...a), new Vector3(...b)];
      const size = to.clone().sub(from);
      const box = new Mesh(
        new BoxGeometry(Math.abs(size.x), Math.abs(size.y), Math.abs(size.z)),
        new MeshBasicMaterial({ color: 0xc4231c, transparent: true, opacity: 0.25 }),
      );
      box.position.copy(from.add(to).multiplyScalar(0.5));
      this.group.add(box);
    }
  }
}
