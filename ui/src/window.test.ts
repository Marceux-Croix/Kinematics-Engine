import { PerspectiveCamera, Raycaster, Vector2, Vector3 } from "three";
import { describe, expect, test } from "vitest";
import { dragJoint } from "./drag";
import { Ghost } from "./ghost";
import { linkPoses } from "./kinematics";
import {
  unpackPicture,
  type ArmState,
  type Joint,
  type Learned,
  type Mechanism,
  type Sequence,
  type Step,
  type Triple,
} from "./protocol";
import { pattern } from "./pattern";
import { change, move, remove } from "./steps";
import { TipHandle } from "./tipHandle";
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
    tip: null,
    motors: [],
    mode: "ready",
    learning: null,
    running: null,
    busy: false,
    bumped: [],
    notice: null,
    skeletons: [],
  };

  test("a locked arm asks for the safety check before anything else", () => {
    const words = describeState({ ...ready, mode: "locked" });
    expect(words.first?.command).toEqual({ type: "area_is_clear" });
    expect(words.notice).toContain("power switch");
  });

  test("a stop shows its reason", () => {
    const words = describeState({ ...ready, mode: "stopped", notice: "Motor 3 is too hot." });
    expect(words.notice).toContain("Motor 3 is too hot.");
  });

  test.each<[Partial<ArmState>, string]>([
    [{}, "Ready"],
    [{ learning: 0.42 }, "Learning: 42%"],
    [{ busy: true }, "Moving"],
    [{ busy: true, running: { step: 2, paused: false } }, "Step 3"],
    [{ busy: true, running: { step: 2, paused: true } }, "Paused"],
  ])("%o is shown as %s", (change, status) => {
    const words = describeState({ ...ready, ...change });
    expect(words.status).toBe(status);
    expect(words.first).toBeNull();
  });
});

describe("the ghost arm", () => {
  test("plays the plan, then waits for the arm and goes away", () => {
    const ghost = new Ghost();
    expect(ghost.at(0, false)).toBeNull();
    ghost.play({ poses: [[0], [1], [3]], seconds: 2 }, 1000);
    expect(ghost.at(1000, false)).toEqual([0]);
    expect(ghost.at(2500, false)).toEqual([2]);
    expect(ghost.at(3100, false)).toEqual([3]);
    expect(ghost.at(9000, true)).toEqual([3]);
    expect(ghost.at(9000, false)).toBeNull();
  });

  test("an empty plan ends the show", () => {
    const ghost = new Ghost();
    ghost.play({ poses: [[0], [1]], seconds: 2 }, 0);
    ghost.play({ poses: [], seconds: 0 }, 10);
    expect(ghost.at(20, true)).toBeNull();
  });
});

describe("steps of a sequence", () => {
  const wait = (name: string): Step => ({ name, do: "wait", seconds: 1 });
  const three: Sequence = { name: "s", model: "", steps: ["a", "b", "c"].map(wait) };
  const names = ({ steps }: Sequence) => steps.map(({ name }) => name).join("");

  test("move, delete and rename", () => {
    expect(names(move(three, 2, -1))).toBe("acb");
    expect(names(move(three, 0, 1))).toBe("bac");
    expect(names(move(three, 0, -1))).toBe("abc");
    expect(names(move(three, 2, 1))).toBe("abc");
    expect(names(remove(three, 1))).toBe("ac");
    expect(names(change(three, 1, wait("x")))).toBe("axc");
    expect(names(three)).toBe("abc");
  });
});

test("the tip ball stays under the pointer", () => {
  const handle = new TipHandle();
  handle.follow([0.1, 0, 0.3]);
  handle.grab(camera);
  const pointer = new Vector2(0.2, -0.1);
  const ray = new Raycaster();
  ray.setFromCamera(pointer, camera);
  handle.drag(ray);
  handle.follow([9, 9, 9]);
  const place = new Vector3(...handle.drop());
  const onScreen = place.clone().project(camera);
  expect(onScreen.x).toBeCloseTo(0.2, 6);
  expect(onScreen.y).toBeCloseTo(-0.1, 6);
  const depth = (point: Vector3) => point.clone().applyMatrix4(camera.matrixWorldInverse).z;
  expect(depth(place)).toBeCloseTo(depth(new Vector3(0.1, 0, 0.3)), 6);
});

test("every sticker has its own pattern", () => {
  const strips = [1, 2, 3, 4, 5, 6, 7].map((seed) => pattern(seed, 34, 5));
  expect(new Set(strips.map((strip) => JSON.stringify(strip))).size).toBe(7);
  expect(pattern(3, 34, 5)).toEqual(strips[2]);
  for (const strip of strips) {
    const black = strip.flat().filter(Boolean).length / (34 * 5);
    expect(black).toBeGreaterThan(0.35);
    expect(black).toBeLessThan(0.65);
  }
});
