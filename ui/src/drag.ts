/** Finds the joint position that keeps a grabbed point under the pointer. */

import { Vector2, Vector3, type Camera } from "three";
import { linkPoses } from "./kinematics";
import type { Mechanism } from "./protocol";

/** A part that the user holds with the pointer. */
export interface Grab {
  /** The joint that the drag turns or slides. */
  joint: number;
  /** The grabbed point in the frame of the joint's child link. */
  point: Vector3;
}

/** Small change of the joint, to find how the point moves on screen. */
const NUDGE = 1e-4;
/** Largest change of the joint in one step, in radians or units of length. */
const LARGEST_STEP = 0.2;
/** Number of steps of the search. */
const ITERATIONS = 12;

/** Returns the joint position, within its range, that brings the grabbed point nearest to the
 * pointer on screen. `pointer` is in normalized screen units, from -1 to 1. */
export function dragJoint(
  model: Mechanism,
  positions: number[],
  grab: Grab,
  pointer: Vector2,
  camera: Camera,
): number {
  const joint = model.joints[grab.joint]!;
  const [low, high] = joint.range.value;
  const trial = [...positions];

  const onScreen = (position: number): Vector2 => {
    trial[grab.joint] = position;
    const world = grab.point.clone().applyMatrix4(linkPoses(model, trial)[joint.child]!);
    const { x, y } = world.project(camera);
    return new Vector2(x, y);
  };

  let position = positions[grab.joint] ?? 0;
  for (let i = 0; i < ITERATIONS; i++) {
    const now = onScreen(position);
    const slope = onScreen(position + NUDGE).sub(now).divideScalar(NUDGE);
    // The added constant keeps the step small when the point moves straight
    // toward the viewer, where the pointer says little about the joint.
    const step = pointer.clone().sub(now).dot(slope) / (slope.lengthSq() + 1e-3);
    position += Math.max(-LARGEST_STEP, Math.min(LARGEST_STEP, step));
    position = Math.max(low, Math.min(high, position));
  }
  return position;
}
