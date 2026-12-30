/** Finds which way is up. The program measures the machine in a frame (a coordinate system)
 * of its own, whose z axis can point down. A webcam stands upright, so the top of the
 * pictures shows where up is. */

import { Quaternion, Vector3 } from "three";
import type { Mechanism, Triple } from "./protocol";

/** An axis of the frame this close to up, as a cosine, is taken as exactly up. */
const CLOSE = 0.6;

/** Returns the direction that is up, as a vector of length 1 in the program's frame. It is the mean
 * of the upward directions of the cameras. Without a camera with a known place, it is +z. */
export function upOf(model: Mechanism | null): Vector3 {
  const up = new Vector3();
  for (const { pose } of model?.cameras ?? []) {
    if (pose.status === "unknown") continue;
    // In a picture, y goes down.
    up.add(new Vector3(0, -1, 0).applyQuaternion(new Quaternion(...pose.value.rotation)));
  }
  if (up.lengthSq() < 1e-6) return new Vector3(0, 0, 1);
  up.normalize();
  return Math.abs(up.z) > CLOSE ? new Vector3(0, 0, Math.sign(up.z)) : up;
}

/** A direction as the person at the machine names it. */
export type Direction = "left" | "right" | "forward" | "back" | "up" | "down";

/** Returns each direction as a vector of length 1 in the program's frame. "forward" is the x
 * axis made level (the y axis when x is almost vertical). */
export function directions(up: Vector3): Record<Direction, Triple> {
  const side = Math.abs(up.x) < 0.9 ? new Vector3(1, 0, 0) : new Vector3(0, 1, 0);
  const forward = side.projectOnPlane(up).normalize();
  const left = up.clone().cross(forward);
  const plain = (way: Vector3) => way.toArray().map((value) => value + 0) as Triple;
  const both = (way: Vector3) => [plain(way), plain(way.clone().negate())] as const;
  const [forwards, back] = both(forward);
  const [lefts, right] = both(left);
  const [ups, down] = both(up);
  return { forward: forwards, back, left: lefts, right, up: ups, down };
}
