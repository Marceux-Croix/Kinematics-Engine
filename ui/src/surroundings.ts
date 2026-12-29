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

export class SurroundingsMesh {
  readonly group = new Group();

  /** `lowest` is used when the program does not know a floor below the machine. It
   * measures the floor along its own axis, which can point down. */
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
