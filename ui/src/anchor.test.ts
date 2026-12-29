import { Matrix4, Quaternion, Vector3 } from "three";
import { expect, test } from "vitest";
import { anchorTo } from "./anchor";
import type { Mechanism, Triple } from "./protocol";
import { known, model } from "./testMachine";

const seenFrom = (translation: Triple, turn: Quaternion): Mechanism => ({
  ...model,
  cameras: [
    { pose: known({ rotation: turn.toArray() as [number, number, number, number], translation }) },
  ],
});

test("two answers in other frames and units lie on each other", () => {
  const turn = new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), 1.9);
  const first = seenFrom([0.6, -0.5, 0.4], turn);
  // The same camera and machine, with another root frame and a unit twice as small.
  const root = new Quaternion().setFromAxisAngle(new Vector3(0, 0, 1), 0.7);
  const moved = new Vector3(0.6, -0.5, 0.4).applyQuaternion(root).multiplyScalar(2);
  const next = seenFrom(moved.toArray(), root.clone().multiply(turn));
  const point = new Vector3(0.1, 0.2, 0.3);
  const there = point.clone().applyQuaternion(root).multiplyScalar(2);
  expect(there.applyMatrix4(anchorTo(first, next)).distanceTo(point)).toBeLessThan(1e-9);
});

test("a camera whose place is only a guess moves nothing", () => {
  const first = seenFrom([0.6, -0.5, 0.4], new Quaternion());
  const next = seenFrom([3, 0, 0], new Quaternion());
  next.cameras![0]!.pose.status = "unknown";
  expect(anchorTo(first, next)).toEqual(new Matrix4());
});

test("without cameras a draft stays in its own frame", () => {
  expect(anchorTo(model, model)).toEqual(new Matrix4());
});
