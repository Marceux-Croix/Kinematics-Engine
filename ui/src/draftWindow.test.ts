// @vitest-environment happy-dom
/** A draft is for the eye only: on the real window, with a program that the test plays,
 * it must not open anything that moves the machine. */

import { beforeAll, expect, test, vi } from "vitest";
import page from "../index.html?raw";
import type { ArmState, Command, Draft, Hello, Mechanism } from "./protocol";
import { fresh, model, ready } from "./testMachine";
import { slide } from "./testMachines";

const drafted: (Mechanism | null)[] = [];

vi.mock("./armView", () => ({
  ArmView: class {
    setShowsRanges() {}
    hello() {}
    update() {}
    play() {}
    release() {}
    draft(model: Mechanism | null) {
      drafted.push(model);
    }
  },
}));

const sent: Command[] = [];
let socket: FakeSocket;

class FakeSocket {
  static readonly OPEN = 1;
  readonly readyState = 1;
  onmessage: ((event: { data: string | ArrayBuffer }) => void) | null = null;
  constructor() {
    socket = this;
  }
  send(text: string) {
    sent.push(JSON.parse(text) as Command);
  }
}

const tell = (message: Hello | ArmState | Draft) =>
  socket.onmessage!({ data: JSON.stringify(message) });
const camera: Hello = { ...fresh, cameras: [{ name: "front", width: 640, height: 480 }] };
const learning: ArmState = {
  ...ready,
  joints: [],
  learning: 0.4,
  draft: { joints: [0, 0], skeletons: [[{ ends: [[0.1, 0.1], [0.5, 0.5]], known: false }]] },
};
const figure = () => document.getElementById("model")!;
const press = (element: Element) =>
  element.dispatchEvent(new MouseEvent("click", { bubbles: true }));
const tabs = () => [...document.querySelectorAll<HTMLButtonElement>("#screens button")];

beforeAll(async () => {
  vi.stubGlobal("WebSocket", FakeSocket);
  document.body.innerHTML = page.split("<body>")[1]!.split("<script")[0]!;
  await import("./main");
  tell(camera);
  tell({ type: "draft", model });
  tell(learning);
});

test("the draft is shown beside the picture, with its label", () => {
  expect(drafted.at(-1)).toEqual(model);
  expect(figure().hidden).toBe(false);
  expect(figure().classList.contains("is-main")).toBe(false);
  expect(figure().querySelector("figcaption")!.textContent).toBe("What it understands so far");
  expect(document.querySelector(".picture figcaption")!.textContent).toBe(
    "front camera: what it understands so far",
  );
});

test("a draft opens no screen and no control that moves the machine", () => {
  // Also in a state that says that the learning is over: the draft alone enables nothing.
  for (const state of [learning, { ...learning, learning: null }]) {
    tell(state);
    for (const tab of tabs()) {
      press(tab);
      if (["Drive", "Model", "Sequence"].includes(tab.textContent!)) {
        expect(document.getElementById("panel")!.hidden, tab.textContent!).toBe(true);
      }
    }
    const picture = document.querySelector<HTMLCanvasElement>(".picture canvas")!;
    for (const type of ["pointerdown", "pointerup"]) {
      picture.dispatchEvent(new PointerEvent(type, { button: 0, bubbles: true }));
    }
    expect(document.querySelector(".picture")!.classList.contains("clickable")).toBe(false);
  }
  expect(sent).toEqual([]);
});

test("what has no part is named beside the picture during learning", () => {
  tell({ ...camera, outputs: [{ id: "h1", quantity: "heat", unit: "fraction", range: [0, 1] }] });
  tell({ type: "draft", model: slide });
  const notes = [...document.querySelectorAll(".motors .notes li")].map((li) => li.textContent);
  expect(notes).toEqual(["Motor 2: The cameras see nothing move with it.", "Output: Heat (h1)"]);
});

test("when the draft ends, the window looks as before", () => {
  tell({ type: "draft", model: null });
  tell({ ...learning, draft: null });
  expect(drafted.at(-1)).toBeNull();
  expect(figure().hidden).toBe(true);
  expect(figure().querySelector("figcaption")!.textContent).toBe("Learned model");
  expect(document.querySelector(".picture figcaption")!.textContent).toBe("front camera");
});
