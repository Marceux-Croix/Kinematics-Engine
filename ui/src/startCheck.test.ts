import { expect, test } from "vitest";
import { prompt } from "./prompt";
import type { ArmState, StartCheck } from "./protocol";
import { startCheck } from "./startCheck";
import { fresh, model, ready } from "./testMachine";

const unsure: StartCheck = { why: "The count began again.", can_look: true, moves: false, looks: false };
const state = (check: Partial<StartCheck>, more: Partial<ArmState> = {}): ArmState => ({
  ...ready,
  ...more,
  start_check: { ...unsure, ...check },
});
const drive = {
  name: "Drive",
  needsModel: true,
  head: () => ({ title: "Move the machine", lead: "" }),
  action: () => null,
};
const learned = { ...fresh, model, learned: true };

test("a machine whose positions are sure asks nothing", () => {
  expect(startCheck(ready)).toBeNull();
  expect(prompt(ready, learned, drive, "", () => {}).action).toBeNull();
});

test("the check is the main action of every screen, and says whether something moves", () => {
  const { action, notice } = prompt(state({}), learned, drive, "", () => {});
  expect(action?.command).toEqual({ type: "check_start" });
  expect(action?.cost).toContain("Nothing moves");
  expect(notice).toEqual({ text: "The count began again.", tone: "ask" });
  expect(startCheck(state({ moves: true }))?.action?.cost).toContain("goes slowly");
});

test("without pictures of the start position a person confirms it", () => {
  const { action } = startCheck(state({ can_look: false }))!;
  expect(action?.command).toEqual({ type: "stands_at_start", it_stands_there: true });
  expect(action?.cost).toContain("only when");
});

test("there is nothing to press while the program looks or the machine moves for it", () => {
  expect(startCheck(state({ looks: true }))?.action).toBeNull();
  const moving = startCheck(state({ moves: true }, { busy: true, notice: "It goes there." }));
  expect(moving).toEqual({ text: "It goes there.", action: null });
  expect(startCheck(state({}, { learning: 0.2 }))).toBeNull();
});

test("the clear area and a refusal come first", () => {
  const locked = prompt(state({}, { mode: "locked" }), learned, drive, "", () => {});
  expect(locked.action?.command).toEqual({ type: "area_is_clear" });
  const refused = prompt(state({}), learned, drive, "Not now.", () => {});
  expect(refused.notice.text).toBe("Not now.");
  expect(refused.action?.command).toEqual({ type: "check_start" });
});
