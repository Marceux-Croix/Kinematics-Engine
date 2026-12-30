/** Marks joints in the 3D view: the line of each axis, and between two of them the distance
 * that a ruler measures. */

import { CylinderGeometry, Group, Mesh, MeshBasicMaterial, Quaternion, SphereGeometry, Vector3 } from "three";
import { axisGap, type Line } from "./axisGap";
import { INK, MARK } from "./colors";
import { linkPoses } from "./kinematics";
import type { Mechanism } from "./protocol";

const UP = new Vector3(0, 1, 0);

/** The drawings of the marked joints. */
export class JointMarks {
  readonly group = new Group();
  private readonly rod = new CylinderGeometry(1, 1, 1, 12);
  private readonly ball = new SphereGeometry(1, 16, 12);
  // The marks show through the parts, which would hide the axes inside them.
  private readonly violet = new MeshBasicMaterial({ color: MARK, depthTest: false, transparent: true });
  private readonly ink = new MeshBasicMaterial({ color: INK, depthTest: false, transparent: true });

  /** Draws the marks of these joints for this pose. `size` is the radius of the machine. */
  show(model: Mechanism | null, joints: number[], positions: number[], size: number): void {
    this.group.clear();
    if (!model) return;
    const poses = linkPoses(model, positions);
    const lines = joints.flatMap((joint): Line[] => {
      const found = model.joints[joint];
      if (!found) return [];
      const pose = poses[found.child]!;
      const at = new Vector3().setFromMatrixPosition(pose);
      const along = new Vector3(...found.axis.value).transformDirection(pose);
      return [{ at, along }];
    });
    const thick = size * 0.012;
    const half = size * 0.35;
    for (const { at, along } of lines) {
      const end = (side: number) => at.clone().addScaledVector(along, side * half);
      this.bar(end(-1), end(1), thick, this.violet);
    }
    if (lines.length !== 2) return;
    const [from, to] = axisGap(lines[0]!, lines[1]!);
    this.bar(from, to, thick * 0.6, this.ink);
    for (const place of [from, to]) {
      const dot = this.add(new Mesh(this.ball, this.ink));
      dot.position.copy(place);
      dot.scale.setScalar(thick * 1.8);
    }
  }

  private add(mesh: Mesh): Mesh {
    mesh.renderOrder = 5;
    this.group.add(mesh);
    return mesh;
  }

  private bar(from: Vector3, to: Vector3, thick: number, look: MeshBasicMaterial): void {
    const along = to.clone().sub(from);
    const mesh = this.add(new Mesh(this.rod, look));
    mesh.position.copy(from).addScaledVector(along, 0.5);
    mesh.scale.set(thick, along.length(), thick);
    mesh.quaternion.copy(new Quaternion().setFromUnitVectors(UP, along.normalize()));
  }
}
