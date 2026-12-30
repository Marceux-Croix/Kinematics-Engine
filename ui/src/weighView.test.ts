// @vitest-environment happy-dom
/** The weighing: the row, the question, the command, the wait for the known weight and the
 * result. */

import { expect, test, vi } from "vitest";
import { LookWatch } from "./lookWatch";
import { ModelPanel } from "./panels/model";
import type { ArmState, Hello } from "./protocol";
import { helped, machine, named, outbox, press } from "./testHelps";
import { known, ready } from "./testMachine";
import { partLine, segmentLine, weighQuestion } from "./weighWords";
import type { PartWeighed, Weighing } from "./weighProtocol";
import { describeState } from "./words";

const sized = (weighing: Weighing | null = null): Hello => ({
  ...helped(),
  model: { ...machine, millimeters_per_unit: known(500) },
  weighing,
});

const weighing = (ask: boolean | null): ArmState => ({
  ...ready,
  job: { kind: "weigh_parts", joint: 1, ask },
  learning: 0.25,
});

const part: PartWeighed = {
  link: 1,
  grams: 250,
  error_grams: 31,
  share: null,
  error_share: null,
  guess: false,
  reason: "estimated from the motor readings and the shape of the part",
};

function screen() {
  const look = new LookWatch();
  const panel = new ModelPanel(outbox().send, look, { redraw: vi.fn(), confirm: vi.fn() });
  const block = () => panel.element.querySelector<HTMLElement>(".weigh")!;
  return { look, panel, block };
}

test("the row appears only for a learned machine with a size", () => {
  const { panel, block } = screen();
  panel.hello(helped());
  expect(block().hidden).toBe(true);
  panel.hello(sized());
  expect(block().hidden).toBe(false);
  panel.state({ ...ready, learning: 0.5, job: { kind: "learning" } });
  expect(block().hidden).toBe(true);
});

test("the row asks first and sends the known weight", () => {
  const { panel, block } = screen();
  const message = sized();
  panel.hello(message);
  block().querySelector("input")!.value = "100";
  press(named(block(), "Weigh the parts"));
  const question = panel.action(ready, message)!;
  expect(question.label).toBe("Move and weigh");
  expect(question.ask).toContain("fasten the 100\u00a0g weight");
  expect(question.ask).toContain("reach its power switch");
  expect(question.command).toEqual({ type: "weigh_parts", area_is_clear: true, known_grams: 100 });
  question.act!();
  panel.state(weighing(null));
  expect(panel.head(weighing(null), message).title).toBe("Weighing the parts");
  expect(block().querySelector(".looking")!.textContent).toContain("weighs joint 2: 25%");
  expect(panel.element.querySelector<HTMLElement>(".helps:not(.weigh)")!.hidden).toBe(true);
  expect(panel.action(weighing(null), message)).toBeNull();
});

test("the program waits for the person who fastens the weight", () => {
  const { panel } = screen();
  const message = sized();
  panel.hello(message);
  for (const [on, label] of [
    [true, "The weight is on"],
    [false, "The weight is off"],
  ] as const) {
    const action = panel.action(weighing(on), message)!;
    expect(action.label).toBe(label);
    panel.state(weighing(on));
    expect(panel.head(weighing(on), message).lead).toContain("The program waits for you.");
    expect(action.ask).toContain("The machine holds still");
    expect(action.command).toEqual({ type: "weight_is_fastened", on });
  }
  expect(describeState(weighing(true)).status).toBe("Waiting for you");
  expect(describeState(weighing(null)).status).toBe("Weighing: 25%");
});

test("a reload during a weighing is found", () => {
  const { look, panel, block } = screen();
  panel.hello(sized());
  panel.state(weighing(null));
  expect([look.target, look.isRunning]).toEqual(["weigh", true]);
  expect(block().hidden).toBe(false);
});

test("each part shows as it comes, then the list with the line about simulation", () => {
  const { panel, block } = screen();
  const segment = { joints: [2], links: [3], grams: null, error_grams: null, share: null, reason: "no sum" };
  panel.hello(sized({ proportions: false, segments: [segment], parts: [], note: "" }));
  expect(block().textContent).toContain("Weight: no sum.");
  const note = "These numbers were tested in simulation only.";
  panel.hello(sized({ proportions: false, segments: [segment], parts: [part], note }));
  expect(block().textContent).toContain("250\u00a0g, usual error 31\u00a0g. An estimate:");
  expect(block().textContent).toContain(note);
});

test("the words mark guesses and proportions", () => {
  expect(partLine({ ...part, guess: true, reason: "not felt" })).toContain("Only a guess: not felt.");
  const shares = { ...part, grams: null, error_grams: null, share: 0.4, error_share: 0.1 };
  expect(partLine(shares)).toContain("40% of the weight of all parts, usual error 10% (in proportion only)");
  const segment = { joints: [0], links: [1], grams: null, error_grams: null, share: 0.25, reason: null };
  expect(segmentLine(segment)).toBe("25% of the weight of all parts (in proportion only).");
  expect(weighQuestion(null)).not.toContain("fasten");
});
