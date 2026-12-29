/** Finds where the machine is and how large it is, so that the view fits a machine of
 * any size. A model has no unit of length before the user measures it. */

import { Box3, Vector3 } from "three";
import { linkPoses } from "./kinematics";
import type { Mechanism } from "./protocol";

export interface Frame {
  center: Vector3;
  /** Half of the diagonal of a box around the machine. */
  radius: number;
  /** Along the direction that is up. */
  lowest: number;
}

/** The frame around all the given poses of the machine together. */
export function frameOf(model: Mechanism, up: Vector3, ...all: number[][]): Frame {
  const box = new Box3();
  let lowest = Infinity;
  for (const positions of all) lowest = Math.min(lowest, include(box, model, up, positions));
  if (box.isEmpty()) return { center: new Vector3(0, 0, 0.2), radius: 0.3, lowest: 0 };
  const size = box.getSize(new Vector3());
  return {
    center: box.getCenter(new Vector3()),
    radius: Math.max(size.length() / 2, 1e-6),
    lowest,
  };
}

/** Adds one pose to the box, and returns its lowest place. */
function include(box: Box3, model: Mechanism, up: Vector3, positions: number[]): number {
  let lowest = Infinity;
  const poses = linkPoses(model, positions);
  model.links.forEach(({ shape }, link) => {
    for (const [start, end, thick] of shape) {
      for (const point of [start, end]) {
        const place = new Vector3(...point).applyMatrix4(poses[link]!);
        lowest = Math.min(lowest, place.dot(up) - thick);
        box.expandByPoint(place.clone().addScalar(thick)).expandByPoint(place.subScalar(thick));
      }
    }
  });
  return lowest;
}
