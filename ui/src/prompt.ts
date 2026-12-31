/** Decides what the head of the side column says: the screen's words, one notice and
 * one main action. */

import type { MainAction, Panel } from "./panels/panel";
import type { ArmState, Hello } from "./protocol";
import { startCheck } from "./startCheck";
import { describeState } from "./words";

/** The head of the side column. */
export interface Prompt {
  /** The heading. */
  title: string;
  /** The text below the heading. */
  lead: string;
  /** A message in a box: its tone says whether it informs, asks or reports a problem. */
  notice: { text: string; tone: "plain" | "ask" | "problem" };
  /** The main button, or null for none. */
  action: MainAction | null;
}

/** The parts of a screen that the head needs. */
type Screen = Pick<Panel, "name" | "needsModel" | "head" | "action">;

/** Builds the head for the open screen. `go` opens another screen. A refusal comes before the
 * screen's question, and the question before the notice about the machine. A machine whose start
 * position is not sure must check it before anything else of the screen. */
export function prompt(
  state: ArmState,
  hello: Hello,
  screen: Screen,
  refusal: string,
  go: (screen: string) => void,
): Prompt {
  const words = describeState(state);
  const isEmpty = screen.needsModel && !hello.model;
  const { title, lead } = isEmpty
    ? { title: screen.head(state, hello).title, lead: "Learn the machine first." }
    : screen.head(state, hello);
  const toLearn = { label: state.job?.kind === "learning" ? "Show learning" : "Go to Learn", act: () => go("Learn") };
  const check = words.first || isEmpty ? null : startCheck(state);
  const action = words.first ?? (isEmpty ? toLearn : check ? check.action : screen.action(state, hello));
  const ask = words.first ? undefined : (action as MainAction | null)?.ask;
  if (refusal) return { title, lead, action, notice: { text: refusal, tone: "problem" } };
  if (check) return { title, lead, action, notice: { text: check.text, tone: check.action ? "ask" : "plain" } };
  if (ask) return { title, lead, action, notice: { text: ask, tone: "ask" } };
  const tone = state.mode === "stopped" ? "problem" : words.first ? "ask" : "plain";
  return { title, lead, action, notice: { text: words.notice, tone } };
}
