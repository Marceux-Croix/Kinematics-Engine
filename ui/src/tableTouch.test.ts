// @vitest-environment happy-dom
/** The touches of the table: the row, the question, the command, the progress and the fact. */

import { expect, test, vi } from "vitest";
import { FactList } from "./factList";
import { HelpsView } from "./helpsView";
import { LookWatch } from "./lookWatch";
import { ModelPanel } from "./panels/model";
import { LearnPanel } from "./panels/learn";
import type { ArmState } from "./protocol";
import { helped, machine, named, outbox, press } from "./testHelps";
import { known, ready } from "./testMachine";
import { describeState } from "./words";

const sized = (...args: Parameters<typeof helped>) => ({
  ...helped(...args),
  model: { ...machine, millimeters_per_unit: known(500) },
});
const touching: ArmState = { ...ready, job: { kind: "touch_table" }, learning: 0.4 };

test("the advice and the row ask first, and the progress takes the place of the helps", () => {
  const look = new LookWatch();
  const hooks = { redraw: vi.fn(), confirm: vi.fn() };
  const panel = new ModelPanel(outbox().send, look, hooks);
  const message = sized([], { kind: "touch_table", text: "Touch the table." });
  panel.hello(message);
  press(panel.element.querySelector(".advice button"));
  expect(look.target).toBe("table");
  const question = panel.action(ready, message)!;
  expect(question.ask).toContain("Check that only the table is near the machine");
  expect(question.command).toEqual({ type: "touch_table", only_the_table_is_near: true });
  question.act!();
  panel.state(touching);
  expect(panel.head(touching, message).title).toBe("Touching the table");
  expect(panel.element.querySelector(".looking")!.textContent).toBe("The machine touches the table: 40%");
  expect(panel.action(touching, message)).toBeNull();
  panel.state(ready);
  expect(look.phase).toBe("none");
});

test("the row under the other helps asks too", () => {
  const look = new LookWatch();
  const helps = new HelpsView(outbox().send, look, new FactList(), { redraw: vi.fn(), confirm: vi.fn() });
  helps.hello(sized());
  press(named(helps.element, "Touch the table"));
  expect([look.phase, look.target]).toEqual(["asking", "table"]);
  expect(helps.marks()).toEqual([]);
});

test("the fact stands in the list", () => {
  const helps = new HelpsView(outbox().send, new LookWatch(), new FactList(), {
    redraw: vi.fn(),
    confirm: vi.fn(),
  });
  helps.hello(sized([{ id: 1, kind: "table", joint: 2, contacts: 9, status: "used", text: "Fits." }]));
  expect(helps.element.querySelector(".given b")!.textContent).toBe("Touches of the table: 9 contacts");
});

test("a reload during a job does not look like learning", () => {
  expect(describeState(touching).status).toBe("Touching: 40%");
  expect(describeState({ ...touching, job: { kind: "look_at_joint", joint: 2 } }).status).toBe("Looking: 40%");
  const look = new LookWatch();
  look.see(touching, 0);
  const learn = new LearnPanel(outbox().send, () => {}, look);
  learn.hello(sized());
  learn.state(touching);
  expect(learn.head(touching, sized()).title).toBe("Touching the table");
  expect(learn.element.querySelector<HTMLElement>(".wait")!.hidden).toBe(true);
});
