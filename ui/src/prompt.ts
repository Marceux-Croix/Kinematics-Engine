/** Decides what the head of the side column says: the screen's words, one notice and
 * one main action. */

import type { MainAction, Panel } from "./panels/panel";
import type { ArmState, Hello } from "./protocol";
import { describeState } from "./words";

export interface Prompt {
  title: string;
  lead: string;
  notice: { text: string; tone: "plain" | "ask" | "problem" };
  action: MainAction | null;
}

type Screen = Pick<Panel, "name" | "needsModel" | "head" | "action">;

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
    ? { title: screen.head(state, hello).title, lead: "The machine must learn itself first. Then you can do this here." }
    : screen.head(state, hello);
  const toLearn = { label: state.learning === null ? "Go to Learn" : "See the learning", act: () => go("Learn") };
  const action = words.first ?? (isEmpty ? toLearn : screen.action(state, hello));
  const ask = words.first ? undefined : (action as MainAction | null)?.ask;
  if (refusal) return { title, lead, action, notice: { text: refusal, tone: "problem" } };
  if (ask) return { title, lead, action, notice: { text: ask, tone: "ask" } };
  const tone = state.mode === "stopped" ? "problem" : words.first ? "ask" : "plain";
  return { title, lead, action, notice: { text: words.notice, tone } };
}
