/** Finds where the machine is and how large it is, so that the view fits a machine of
 * any size. A model has no unit of length before the user measures it. */

import { Box3, Vector3 } from "three";
import { isBody } from "./bodyData";
import { linkPoses } from "./kinematics";
import type { Mechanism, Triple } from "./protocol";

/** Where the machine is and how large it is, in the units of the model. */
export interface Frame {
  /** Middle of the box around the machine. */
  center: Vector3;
  /** Half of the diagonal of a box around the machine. */
  radius: number;
  /** Height of the lowest place, measured along the direction that is up. */
  lowest: number;
}

/** Returns the frame around all the given poses of the machine together. A pose is one position
 * per joint. Gives a default size for a machine without shapes. */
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

/** Adds one pose of the machine to the box, and returns its lowest height along `up`. */
function include(box: Box3, model: Mechanism, up: Vector3, positions: number[]): number {
  let lowest = Infinity;
  const poses = linkPoses(model, positions);
  model.links.forEach(({ shape, body }, link) => {
    // What is drawn: the corners of a solid shape, else the two ends of each bar.
    const reach: [Triple, number][] = isBody(body)
      ? body.corners.map((corner) => [corner, 0])
      : shape.flatMap(([start, end, thick]): [Triple, number][] => [[start, thick], [end, thick]]);
    for (const [point, thick] of reach) {
      const place = new Vector3(...point).applyMatrix4(poses[link]!);
      lowest = Math.min(lowest, place.dot(up) - thick);
      box.expandByPoint(place.clone().addScalar(thick)).expandByPoint(place.subScalar(thick));
    }
  });
  return lowest;
}
