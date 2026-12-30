// @vitest-environment happy-dom
import { expect, test, vi } from "vitest";
import { FactList } from "./factList";
import { HelpsView } from "./helpsView";
import { LookWatch } from "./lookWatch";
import { helped, machine, named, outbox, press } from "./testHelps";
import { fresh, known, ready } from "./testMachine";

const view = () => {
  const look = new LookWatch();
  const list = new FactList();
  list.setModel(machine);
  const hooks = { redraw: vi.fn(), confirm: vi.fn() };
  const helps = new HelpsView(outbox().send, look, list, hooks);
  return { helps, look, list, hooks };
};
const sized = () => {
  const message = helped();
  return { ...message, model: { ...machine, millimeters_per_unit: known(500) } };
};

test("there are no helps before the learning", () => {
  const { helps } = view();
  helps.hello(fresh);
  expect(helps.element.hidden).toBe(true);
  expect(helps.first.hidden).toBe(true);
});

test("without a size, the only length form stands at the top", () => {
  const { helps } = view();
  helps.hello(helped());
  expect(helps.first.contains(helps.length.element)).toBe(true);
  expect(helps.marks()).toEqual([0, 1]);
  helps.hello(sized());
  expect(helps.first.hidden).toBe(true);
  expect(helps.element.contains(helps.length.element)).toBe(true);
  expect(helps.marks()).toEqual([]);
});

test("the advice asks before a look, and the progress takes the place of the helps", () => {
  const { helps, look, hooks } = view();
  helps.hello(sized());
  press(named(helps.element, "Look again at joint 3"));
  expect([look.phase, look.joint]).toEqual(["asking", 2]);
  expect(hooks.confirm).toHaveBeenCalled();
  expect(helps.marks()).toEqual([2]);
  expect(helps.element.querySelector<HTMLElement>(".advice")!.hidden).toBe(true);
  look.start(0);
  const report = { ...ready, job: { kind: "look_at_joint" as const, joint: 2 }, learning: 0.4 };
  look.see(report, 1);
  helps.state(report);
  expect(helps.element.querySelector(".looking")!.textContent).toBe("The program looks at joint 3: 40%");
  expect(helps.element.querySelector<HTMLElement>(".offers")!.hidden).toBe(true);
});

test("the open section offers its joints", () => {
  const { helps, list } = view();
  helps.hello(sized());
  const [more, look] = helps.element.querySelectorAll("details");
  more!.open = true;
  look!.open = true;
  look!.dispatchEvent(new Event("toggle"));
  expect(list.element.querySelectorAll("button")).toHaveLength(3);
  look!.open = false;
  look!.dispatchEvent(new Event("toggle"));
  expect(list.element.querySelectorAll("button")).toHaveLength(0);
});

test("while the program calculates, it says so", () => {
  const { helps } = view();
  const message = sized();
  helps.hello({ ...message, helps: { ...message.helps, working: true } });
  expect(helps.element.querySelector<HTMLElement>(".calculating")!.hidden).toBe(false);
});
