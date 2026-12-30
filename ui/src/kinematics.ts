/** Link poses from joint positions, for display and dragging. A pose is the place and turn of a
 * link (one rigid part). */

import { Matrix4, Quaternion, Vector3 } from "three";
import type { Joint, Mechanism } from "./protocol";

/** A scale of 1, which changes no size. */
const ONE = new Vector3(1, 1, 1);

/** Returns how a joint moves its link at `position`: a turn about the axis (radians), a shift along
 * it (units of length), or nothing. */
export function jointMotion(joint: Joint, position: number): Matrix4 {
  const axis = new Vector3(...joint.axis.value).normalize();
  switch (joint.kind.value) {
    case "rotating":
      return new Matrix4().makeRotationAxis(axis, position);
    case "sliding":
      return new Matrix4().setPosition(axis.multiplyScalar(position));
    case "fixed":
      return new Matrix4();
  }
}

/** Returns the pose of each link in the frame of the first link, for these joint positions. A
 * missing position counts as zero. Pins that close loops are not solved here. */
export function linkPoses(model: Mechanism, positions: number[]): Matrix4[] {
  const poses = new Map<number, Matrix4>();
  const pose = (link: number): Matrix4 => {
    const known = poses.get(link);
    if (known) return known;
    const index = model.joints.findIndex((joint) => joint.child === link);
    const joint = model.joints[index];
    const result = new Matrix4();
    if (joint) {
      const { rotation, translation } = joint.origin.value;
      const origin = new Matrix4().compose(
        new Vector3(...translation),
        new Quaternion(...rotation),
        ONE,
      );
      result
        .copy(pose(joint.parent))
        .multiply(origin)
        .multiply(jointMotion(joint, positions[index] ?? 0));
    }
    poses.set(link, result);
    return result;
  };
  return model.links.map((_, link) => pose(link));
}
