import { expect, test } from "vitest";
import type { MainAction } from "./panels/panel";
import { prompt } from "./prompt";
import { fresh, model, ready } from "./testMachine";

const own: MainAction = { label: "Own", command: { type: "learn" } };
const screen = (needsModel: boolean, action: MainAction | null = own) => ({
  name: "Any",
  needsModel,
  head: () => ({ title: "Title", lead: "Lead" }),
  action: () => action,
});
const go = () => {};

test("the safety check comes before the action of any screen", () => {
  const { action, notice } = prompt({ ...ready, mode: "locked" }, fresh, screen(true), "", go);
  expect(action?.command).toEqual({ type: "area_is_clear" });
  expect(notice.tone).toBe("ask");
});

test("a screen that needs the model leads to Learn until there is one", () => {
  const places: string[] = [];
  const { action, lead } = prompt(ready, fresh, screen(true), "", (name) => places.push(name));
  expect(lead).toContain("Learn the machine first");
  action?.act?.();
  expect(places).toEqual(["Learn"]);
  expect(prompt(ready, { ...fresh, model }, screen(true), "", go).action).toBe(own);
  expect(prompt(ready, fresh, screen(false), "", go).action).toBe(own);
});

test("a refusal is shown in place of an older notice", () => {
  const { notice } = prompt({ ...ready, notice: "Old." }, fresh, screen(false), "Not now.", go);
  expect(notice).toEqual({ text: "Not now.", tone: "problem" });
});

test("an action can ask a question first", () => {
  const { notice } = prompt(ready, fresh, screen(false, { ...own, ask: "Is it clear?" }), "", go);
  expect(notice).toEqual({ text: "Is it clear?", tone: "ask" });
});
