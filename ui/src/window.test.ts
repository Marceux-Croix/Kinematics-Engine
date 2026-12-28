import { PerspectiveCamera, Vector2, Vector3 } from "three";
import { describe, expect, test } from "vitest";
import { dragJoint } from "./drag";
import { linkPoses } from "./kinematics";
import {
  unpackPicture,
  type ArmState,
  type Joint,
  type Learned,
  type Mechanism,
  type Triple,
} from "./protocol";
import { describeState } from "./words";

const known = <T>(value: T): Learned<T> => ({ value, deviation: 0, status: "verified" });

function joint(index: number, axis: Triple, kind: "rotating" | "sliding" = "rotating"): Joint {
  return {
    name: `joint ${index + 1}`,
    parent: index,
    child: index + 1,
    kind: known(kind),
    origin: known({ rotation: [0, 0, 0, 1] as const, translation: [0, 0, 0.2] as Triple }) as Joint["origin"],
    axis: known(axis),
    range: known<[number, number]>([-1.5, 1.5]),
  };
}

const model: Mechanism = {
  links: ["base", "upper", "fore"].map((name) => ({ name, shape: [[[0, 0, 0], [0, 0, 0.2], 0.02]] })),
  joints: [joint(0, [0, 1, 0]), joint(1, [0, 1, 0])],
};

const camera = new PerspectiveCamera(40, 1.5, 0.01, 20);
camera.up.set(0, 0, 1);
camera.position.set(0.3, -1.2, 0.4);
camera.lookAt(0, 0, 0.3);
camera.updateMatrixWorld();

const screen = (arm: Mechanism, positions: number[], link: number, point: Vector3) => {
  const { x, y } = point.clone().applyMatrix4(linkPoses(arm, positions)[link]!).project(camera);
  return new Vector2(x, y);
};

test("link poses follow the chain", () => {
  const tip = new Vector3(0, 0, 0.2).applyMatrix4(linkPoses(model, [Math.PI / 2, 0])[2]!);
  expect(tip.distanceTo(new Vector3(0.4, 0, 0.2))).toBeLessThan(1e-9);
});

describe("dragging", () => {
  const point = new Vector3(0.02, 0, 0.15);

  test.each([-1.1, -0.3, 0.4, 1.2])("finds the joint angle %f under the pointer", (angle) => {
    const pointer = screen(model, [0.3, angle], 2, point);
    const found = dragJoint(model, [0.3, 0], { joint: 1, point }, pointer, camera);
    expect(found).toBeCloseTo(angle, 3);
  });

  test("works for a sliding joint", () => {
    const slider: Mechanism = { ...model, joints: [joint(0, [1, 0, 0], "sliding"), model.joints[1]!] };
    const pointer = screen(slider, [0.12, 0], 1, point);
    expect(dragJoint(slider, [0, 0], { joint: 0, point }, pointer, camera)).toBeCloseTo(0.12, 3);
  });

  test("stops at the end of the joint's range", () => {
    const pointer = screen(model, [0, 2.2], 2, point);
    const found = dragJoint(model, [0, 1.4], { joint: 1, point }, pointer, camera);
    expect(found).toBeLessThanOrEqual(1.5);
    expect(found).toBeGreaterThan(1.4);
  });
});

test("a picture message is unpacked", () => {
  const data = new Uint8Array([0, 1, 0, 2, 0, 1, 10, 20, 30, 40, 50, 60]).buffer;
  const picture = unpackPicture(data);
  expect([picture.camera, picture.width, picture.height]).toEqual([1, 2, 1]);
  expect([...picture.rgb]).toEqual([10, 20, 30, 40, 50, 60]);
});

describe("words for the user", () => {
  const ready: ArmState = {
    type: "state",
    joints: [0],
    goals: [null],
    mode: "ready",
    learning: null,
    notice: null,
    skeletons: [],
  };

  test("a locked arm asks for the safety check and nothing else", () => {
    const words = describeState({ ...ready, mode: "locked" }, false);
    expect(words.action?.command).toEqual({ type: "area_is_clear" });
    expect(words.notice).toContain("power switch");
  });

  test("a stop shows its reason", () => {
    const words = describeState({ ...ready, mode: "stopped", notice: "Motor 3 is too hot." }, true);
    expect(words.notice).toContain("Motor 3 is too hot.");
  });

  test("learning offers no second action", () => {
    const words = describeState({ ...ready, learning: 0.42 }, false);
    expect(words.status).toContain("42%");
    expect(words.action).toBeNull();
  });

  test("movement is shown", () => {
    expect(describeState({ ...ready, goals: [0.5] }, false).status).toBe("Moving");
  });
});
