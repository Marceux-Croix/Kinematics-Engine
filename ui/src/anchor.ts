/** Keeps drafts in one place in the 3D view. Each answer of the learning chooses its own
 * root frame and unit of length. The camera stands still, so it shows how two answers
 * lie to each other. */

import { Matrix4, Quaternion, Vector3 } from "three";
import type { Mechanism } from "./protocol";

/** Returns the transform that takes a point from the frame of `next` to the frame of `first`,
 * with the unit of length adjusted. Without a known camera in both, it changes nothing. */
export function anchorTo(first: Mechanism, next: Mechanism): Matrix4 {
  // The place of a camera that sees too little is only a guess, and shows nothing.
  const placed = (model: Mechanism) => {
    const pose = model.cameras?.[0]?.pose;
    return pose && pose.status !== "unknown" ? pose.value : null;
  };
  const from = placed(next);
  const to = placed(first);
  if (!from || !to) return new Matrix4();
  const at = (translation: [number, number, number], rotation: readonly number[], scale: number) =>
    new Matrix4().compose(
      new Vector3(...translation).multiplyScalar(scale),
      new Quaternion().fromArray(rotation),
      new Vector3(1, 1, 1),
    );
  const length = new Vector3(...from.translation).length();
  const scale = length > 0 ? new Vector3(...to.translation).length() / length : 1;
  // Into the camera of the next answer, then into the unit and the root of the first.
  const toCamera = at(from.translation, from.rotation, 1).invert();
  return at(to.translation, to.rotation, 1)
    .multiply(new Matrix4().makeScale(scale, scale, scale))
    .multiply(toCamera);
}
