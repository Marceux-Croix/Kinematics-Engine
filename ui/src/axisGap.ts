/** The shortest way between two joint axes: the distance that a ruler measures. */

import { Vector3 } from "three";

/** A line in space: a point on it and its direction. */
export interface Line {
  at: Vector3;
  along: Vector3;
}

/** The two points, one on each line, that lie nearest to each other. For parallel lines, the
 * way starts at the point of the second line. */
export function axisGap(a: Line, b: Line): [Vector3, Vector3] {
  const u = a.along.clone().normalize();
  const v = b.along.clone().normalize();
  const between = a.at.clone().sub(b.at);
  const cos = u.dot(v);
  const rest = 1 - cos * cos;
  const onB = rest < 1e-6 ? 0 : (v.dot(between) - cos * u.dot(between)) / rest;
  const second = b.at.clone().addScaledVector(v, onB);
  const first = a.at.clone().addScaledVector(u, u.dot(second.clone().sub(a.at)));
  return [first, second];
}
