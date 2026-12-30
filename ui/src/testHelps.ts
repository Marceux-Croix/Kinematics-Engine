/** A learned machine with three joints, of which the last is not known, for the tests. */

import type { Command, Hello } from "./protocol";
import { fresh, joint, model } from "./testMachine";
import type { Advice, Fact } from "./helpsProtocol";

const third = joint(2, [1, 0, 0]);
third.axis = { ...third.axis, status: "unknown" };

export const machine = {
  ...model,
  links: [...model.links, { name: "hand", shape: model.links[0]!.shape }],
  joints: [...model.joints, third],
};

export const helped = (
  facts: Fact[] = [],
  advice: Advice = { kind: "look_at_joint", joint: 2, text: "Look again at joint 3." },
): Hello => ({
  ...fresh,
  model: machine,
  learned: true,
  measurable: [{ joints: [0, 1], distance: 0.2 }],
  helps: { available: true, reason: null, working: false, facts, advice },
});

/** Collects the commands that a form sends. */
export function outbox() {
  const sent: Command[] = [];
  return { sent, send: (command: Command) => void sent.push(command) };
}

/** Presses the element. */
export const press = (element: Element | null | undefined) => (element as HTMLElement).click();

/** The button with these words. */
export const named = (root: Element, words: string) =>
  [...root.querySelectorAll("button")].find((each) => each.textContent === words)!;
