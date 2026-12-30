// @vitest-environment happy-dom
import { expect, test, vi } from "vitest";
import { MarkSteps, movesTip, touchCount } from "./markSteps";
import { helped, machine, named, outbox, press } from "./testHelps";
import { ready } from "./testMachine";

test("the count says how many more touches help", () => {
  expect(touchCount(0)).toContain("2 or more");
  expect(touchCount(1)).toBe("1 touch. One more is necessary.");
  expect(touchCount(3)).toContain("sufficient");
  expect(touchCount(6)).toBe("6 touches. This is good.");
  expect([movesTip(machine, 2), movesTip(machine, 0)]).toEqual([true, false]);
});

test("the first touch starts a mark, and the next ones go to it", () => {
  vi.useFakeTimers();
  const { sent, send } = outbox();
  const steps = new MarkSteps(send, () => {});
  steps.hello(helped());
  const button = named(steps.element, "The tip is on the mark");
  press(button);
  press(button);
  expect(sent).toEqual([{ type: "add_touch", joint: 2, mark: null }]);
  const mark = { id: 7, kind: "mark", joint: 2, touches: 1, error: 1, status: "waiting", text: "" } as const;
  steps.hello(helped([mark]));
  press(button);
  expect(sent.at(-1)).toEqual({ type: "add_touch", joint: 2, mark: 7 });
  vi.advanceTimersByTime(3000);
  expect(button.disabled).toBe(false);
  steps.state({ ...ready, busy: true });
  expect(button.disabled).toBe(true);
  vi.useRealTimers();
});
