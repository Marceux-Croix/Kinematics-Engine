// @vitest-environment happy-dom
import { expect, test, vi } from "vitest";
import { AdviceCard } from "./adviceCard";
import { machine, press } from "./testHelps";
import { model } from "./testMachine";

test("the advice has one button, and none when nothing is to do", () => {
  const take = vi.fn();
  const card = new AdviceCard(take);
  const advice = { kind: "touch_mark", joint: 2, text: "Touch a mark." } as const;
  card.show(advice, machine);
  press(card.element.querySelector("button"));
  expect(take).toHaveBeenCalledWith(advice);
  card.show({ kind: "nothing", text: "All joints are known." }, model);
  expect(card.element.querySelector("button")!.hidden).toBe(true);
  expect(card.element.textContent).toBe("All joints are known.");
  expect(card.element.classList.contains("is-complete")).toBe(true);
});
