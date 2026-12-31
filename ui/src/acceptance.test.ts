// @vitest-environment happy-dom
/** U1, U2 and U3 on the real window: the page and main.ts, with a program that the
 * test plays. Only the 3D view is left out, because it needs a graphics card. */

import { beforeAll, describe, expect, test, vi } from "vitest";
import page from "../index.html?raw";
import type { ArmState, Command, Hello } from "./protocol";
import { fresh, model, ready } from "./testMachine";

vi.mock("./armView", () => ({
  ArmView: class {
    setShowsRanges() {}
    mark() {}
    hello() {}
    update() {}
    play() {}
    draft() {}
    release() {}
  },
}));

const sent: Command[] = [];
let socket: FakeSocket;

class FakeSocket {
  static readonly OPEN = 1;
  readonly readyState = 1;
  onmessage: ((event: { data: string }) => void) | null = null;
  constructor() {
    socket = this;
  }
  send(text: string) {
    sent.push(JSON.parse(text) as Command);
  }
}

const tell = (message: Hello | ArmState) => socket.onmessage!({ data: JSON.stringify(message) });
const motor = { id: "1", time: { secs: 0, nanos: 0 }, position: 0, velocity: 0, load: 0, temperature_celsius: 25 };
const found: ArmState = { ...ready, motors: [motor] as unknown as ArmState["motors"], joints: [] };
const learned: Hello = { ...fresh, model, learned: true, sequence: { name: "", model: "", steps: [] } };
const moving: ArmState = { ...found, joints: [0, 0] };

/** Whether a user can see the element without opening anything. */
function isShown(element: Element): boolean {
  for (let at: Element | null = element; at; at = at.parentElement) {
    if ((at as HTMLElement).hidden) return false;
    const parent: Element | null = at.parentElement;
    if (parent?.tagName === "DETAILS" && !(parent as HTMLDetailsElement).open && at.tagName !== "SUMMARY") {
      return false;
    }
  }
  return true;
}

const primaries = () => [...document.querySelectorAll<HTMLButtonElement>(".btn.primary")].filter(isShown);
const press = (element: HTMLElement) => element.dispatchEvent(new MouseEvent("click", { bubbles: true }));
const tabs = () => [...document.querySelectorAll<HTMLButtonElement>("#screens button")];
const space = (on: Element) => {
  for (const type of ["keydown", "keyup"]) {
    on.dispatchEvent(new KeyboardEvent(type, { code: "Space", bubbles: true, cancelable: true }));
  }
};

beforeAll(async () => {
  vi.stubGlobal("WebSocket", FakeSocket);
  document.body.innerHTML = page.split("<body>")[1]!.split("<script")[0]!;
  await import("./main");
});

test("U1: from plugged in to learned takes at most five clicks", () => {
  let clicks = 0;
  const click = (label: string) => {
    const [main, ...more] = primaries();
    expect(more).toEqual([]);
    expect(main?.textContent).toBe(label);
    press(main!);
    clicks += 1;
  };
  tell(fresh);
  tell({ ...found, mode: "locked" });
  click("The area is clear");
  expect(sent.at(-1)).toEqual({ type: "area_is_clear" });
  tell(found);
  click("Continue");
  click("Learn this machine");
  expect(sent.at(-1)).toEqual({ type: "learn" });
  tell({ ...found, learning: 0.5 });
  expect(primaries()).toEqual([]);
  tell(learned);
  tell(moving);
  expect(document.querySelector("#side h1")?.textContent).toBe("Learning is complete");
  expect(clicks).toBeLessThanOrEqual(5);
});

const situations: [string, Hello, ArmState][] = [
  ["nothing learned, locked", fresh, { ...found, mode: "locked" }],
  ["nothing learned", fresh, found],
  ["learning", fresh, { ...found, learning: 0.3 }],
  ["learned", learned, moving],
  ["stopped", learned, { ...moving, mode: "stopped" }],
  ["guided by hand", learned, { ...moving, mode: "guiding" }],
  ["a sequence runs", learned, { ...moving, busy: true, running: { step: 0, paused: false } }],
  ["a camera was moved", learned, { ...moving, bumped: [0] }],
  [
    "the start position is not sure",
    learned,
    { ...moving, start_check: { why: "Look first.", can_look: true, moves: false, looks: false } },
  ],
];

describe.each(situations)("when %s", (_, hello, state) => {
  test("U2: every screen has at most one main button", () => {
    tell(hello);
    tell(state);
    expect(tabs().map((tab) => tab.textContent)).toEqual(["Connect", "Learn", "Drive", "Model", "Sequence"]);
    for (const tab of tabs()) {
      press(tab);
      expect(primaries().length, `${tab.textContent}`).toBeLessThanOrEqual(1);
    }
  });

  test("U3: the Stop button and the space bar work on every screen", () => {
    tell(hello);
    tell(state);
    const stop = document.getElementById("stop")!;
    for (const tab of tabs()) {
      press(tab);
      expect(isShown(stop) && !stop.closest("#side"), `${tab.textContent}`).toBe(true);
      for (const act of [() => press(stop), () => space(document.body), () => space(tab)]) {
        const before = sent.length;
        act();
        expect(sent.slice(before), `${tab.textContent}`).toEqual([{ type: "stop" }]);
      }
    }
  });
});

const drawerOf = (title: string) =>
  [...document.querySelectorAll<HTMLDetailsElement>("#panel details")].find(
    (each) => each.querySelector("summary")?.textContent === title,
  )!;

test("U2: Drive folds its buttons and sliders until they are asked for", () => {
  tell(learned);
  tell(moving);
  const show = (name: string) => press(tabs().find((tab) => tab.textContent === name)!);
  const controls = () =>
    [...document.querySelectorAll("#panel button, #panel input, #panel select")].filter(isShown);
  show("Drive");
  const fold = drawerOf("Buttons and sliders");
  expect(fold.open).toBe(false);
  expect(fold.querySelectorAll("input[type=range]").length).toBe(model.joints.length);
  expect(controls()).toEqual([]);
  // Every browser reaches a summary with the Tab key and opens it with Enter. The DOM
  // of this test does not say so, so the test checks that it is one, not taken out of
  // that order.
  const line = fold.firstElementChild as HTMLElement;
  expect(line.tagName).toBe("SUMMARY");
  expect(line.getAttribute("tabindex")).toBeNull();
  press(line);
  expect(fold.open).toBe(true);
  expect(controls().length).toBeGreaterThan(0);
  show("Model");
  show("Drive");
  expect(drawerOf("Buttons and sliders").open).toBe(true);
  press(line);
});

test("U2: on Sequence only the main action stands out", () => {
  tell(learned);
  tell(moving);
  press(tabs().at(-1)!);
  expect(primaries().map((button) => button.textContent)).toEqual(["Add this position"]);
  const run = [...document.querySelectorAll("#panel button")].find((b) => b.textContent === "Run")!;
  expect(run.className).toBe("btn");
});

/** The one place where the space bar is not Stop: while the user writes a name. */
test("U3: in a text field the space bar writes a space", () => {
  tell(learned);
  tell(moving);
  press(tabs().at(-1)!);
  const field = document.querySelector<HTMLInputElement>("#panel input[type=text]")!;
  const before = sent.length;
  space(field);
  expect(sent.length).toBe(before);
});
