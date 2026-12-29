// @vitest-environment happy-dom
/** The 3D view with drafts. Only the drawing on the graphics card is left out. */

import { Vector3, type PerspectiveCamera } from "three";
import { expect, test, vi } from "vitest";
import { ArmView } from "./armView";
import type { Mechanism } from "./protocol";
import { fresh, joint, model, ready } from "./testMachine";
import { TipChoice } from "./tipChoice";
import { fourBar, hand, slide } from "./testMachines";

vi.mock("three", async (original) => ({
  ...(await original<typeof import("three")>()),
  WebGLRenderer: class {
    readonly shadowMap = { enabled: false };
    readonly domElement = document.createElement("canvas");
    setPixelRatio() {}
    setSize() {}
    render() {}
  },
}));

const listeners = { drag: vi.fn(), hold: vi.fn(), tip: vi.fn() };
const container = document.createElement("div");
const view = new ArmView(container, listeners, new TipChoice());
const camera = () => (view as unknown as { camera: PerspectiveCamera }).camera;
const drafted = (joints: number[]) =>
  view.update({ ...ready, joints: [], learning: 0.4, draft: { joints, skeletons: [] } });

/** A draft with other joints: the first one slides now, and there is one more. */
const changed: Mechanism = {
  links: [...model.links, model.links[2]!],
  joints: [joint(0, [1, 0, 0], "sliding"), model.joints[1]!, joint(2, [0, 0, 1])],
};

test("later drafts change the shape and leave the user's view alone", () => {
  view.hello(fresh);
  view.draft(model);
  drafted([0, 0]);
  // The user turns the view.
  camera().position.add(new Vector3(0.3, 0.2, 0.1));
  const chosen = camera().position.clone();
  view.draft(changed);
  // A state that still has the old number of joints does no harm.
  drafted([0, 0]);
  drafted([0.1, 0.2, 0.3]);
  view.draft(model);
  drafted([0, 0]);
  expect(camera().position.distanceTo(chosen)).toBeLessThan(1e-12);
  // The learned model turns the view to itself again.
  view.hello({ ...fresh, model, learned: true });
  view.draft(null);
  view.update(ready);
  expect(camera().position.distanceTo(chosen)).toBeGreaterThan(0.01);
});

test("a draft that turns into another structure follows without an error", () => {
  view.hello(fresh);
  view.draft(model);
  drafted([0, 0]);
  const chosen = camera().position.clone();
  for (const next of [hand, fourBar, slide, model]) {
    view.draft(next);
    drafted(next.joints.map(() => 0.1));
  }
  expect(camera().position.distanceTo(chosen)).toBeLessThan(1e-12);
});

test("a draft cannot be taken hold of", () => {
  view.hello(fresh);
  view.draft(model);
  drafted([0, 0]);
  const canvas = container.querySelector("canvas")!;
  canvas.setPointerCapture = () => {};
  for (const type of ["pointerdown", "pointermove", "pointerup"]) {
    canvas.dispatchEvent(new PointerEvent(type, { clientX: 0, clientY: 0 }));
  }
  expect(listeners.drag).not.toHaveBeenCalled();
  expect(listeners.hold).not.toHaveBeenCalled();
  expect(listeners.tip).not.toHaveBeenCalled();
});
