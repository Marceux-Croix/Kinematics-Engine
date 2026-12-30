/** Shows the lowest known place as rings on the ground, and the boxes that the machine stays away
 * from. */

import {
  BoxGeometry,
  Group,
  LineSegments,
  Mesh,
  MeshBasicMaterial,
  PlaneGeometry,
  ShadowMaterial,
  Vector3,
} from "three";
import { KEEP_OUT } from "./colors";
import { floorRings } from "./floorRings";
import type { Hello } from "./protocol";

/** The ground and the boxes in the 3D view. A "mesh" is a surface that the 3D library draws. */
export class SurroundingsMesh {
  readonly group = new Group();

  /** Draws the ground and the boxes again. `floor` is the height below which the arm has never
   * been, along the program's z axis, so it is used only when z is exactly `up`; else the ground
   * is at `lowest`, the lowest place of the drawn machine. `size` is the radius of the machine. */
  show({ floor, boxes }: Pick<Hello, "floor" | "boxes">, up: Vector3, lowest: number, size: number): void {
    this.clear();
    const height = up.z === 1 ? (floor ?? lowest) : lowest;
    const ground = new Group();
    ground.quaternion.setFromUnitVectors(new Vector3(0, 0, 1), up);
    ground.position.copy(up).multiplyScalar(height);
    const side = size * 6;
    const shadow = new Mesh(new PlaneGeometry(side, side), new ShadowMaterial({ opacity: 0.14 }));
    shadow.receiveShadow = true;
    ground.add(floorRings(side / 2), shadow);
    this.group.add(ground);
    for (const [a, b] of boxes) {
      const [from, to] = [new Vector3(...a), new Vector3(...b)];
      const sides = to.clone().sub(from);
      const box = new Mesh(
        new BoxGeometry(Math.abs(sides.x), Math.abs(sides.y), Math.abs(sides.z)),
        new MeshBasicMaterial({ color: KEEP_OUT, transparent: true, opacity: 0.25 }),
      );
      box.position.copy(from.add(to).multiplyScalar(0.5));
      this.group.add(box);
    }
  }

  /** Removes all shapes and frees their graphics memory. */
  private clear(): void {
    this.group.traverse((each) => {
      if (each instanceof Mesh || each instanceof LineSegments) {
        each.geometry.dispose();
        each.material.dispose();
      }
    });
    this.group.clear();
  }
}
