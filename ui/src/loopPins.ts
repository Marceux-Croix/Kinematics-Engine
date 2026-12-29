/** Marks the pins that close loops of links. */

import { CylinderGeometry, Group, Mesh, MeshStandardMaterial, Quaternion, SphereGeometry, Vector3 } from "three";
import { PARTS } from "./colors";
import { linkPoses } from "./kinematics";
import type { Mechanism } from "./protocol";

/** The mark's size as a share of the size of the machine. */
const HEAD = 0.035;
const UP = new Vector3(0, 1, 0);

export class LoopPins {
  readonly group = new Group();

  constructor(
    private readonly model: Mechanism,
    size: number,
  ) {
    this.group.name = "pins";
    const unsure = new Set(
      model.joints.filter(({ axis }) => axis.status === "unknown").map(({ child }) => child),
    );
    for (const { link_a, link_b, pose_a } of model.loops ?? []) {
      const isGuess = unsure.has(link_a) || unsure.has(link_b);
      const material = new MeshStandardMaterial({
        color: PARTS[0],
        transparent: isGuess,
        opacity: isGuess ? 0.45 : 1,
      });
      const head = new Mesh(new SphereGeometry(size * HEAD, 16, 12), material);
      // The pin lies along the z axis of its pose.
      const pin = new Mesh(new CylinderGeometry(size * HEAD * 0.4, size * HEAD * 0.4, size * HEAD * 5, 12), material);
      pin.quaternion.setFromUnitVectors(
        UP,
        new Vector3(0, 0, 1).applyQuaternion(new Quaternion(...pose_a.rotation)),
      );
      const mark = new Group();
      mark.add(head, pin);
      this.group.add(mark);
    }
  }

  place(positions: number[]): void {
    const poses = linkPoses(this.model, positions);
    (this.model.loops ?? []).forEach(({ link_a, pose_a }, index) => {
      const at = new Vector3(...pose_a.translation).applyMatrix4(poses[link_a]!);
      this.group.children[index]!.position.copy(at);
    });
  }

  dispose(): void {
    this.group.traverse((each) => {
      if (!(each instanceof Mesh)) return;
      each.geometry.dispose();
      (each.material as MeshStandardMaterial).dispose();
    });
    this.group.removeFromParent();
  }
}
