/** Draws the head of the side column. */

import { button, make } from "./elements";
import type { MainAction } from "./panels/panel";
import type { Prompt } from "./prompt";

/** The head of the side column: title, text, notice and main button. */
export class Lead {
  readonly element = make("header", { className: "lead" });
  private readonly title = make("h1");
  private readonly words = make("p");
  private readonly notice = make("div", { className: "notice", hidden: true, role: "alert" });
  private readonly main = button("", () => this.next && this.onAction(this.next), "btn primary");
  private readonly cancel = button("Not now", () => this.next?.cancel?.(), "btn");
  private readonly cost = make("p", { className: "cost" });
  private readonly act = make("div", { className: "act", hidden: true });
  /** The action that a press on the main button runs. */
  private next: MainAction | null = null;

  /** `onAction` runs when the main button is pressed. */
  constructor(private readonly onAction: (action: MainAction) => void) {
    this.act.append(this.main, this.cancel, this.cost);
    this.element.append(this.title, this.words, this.notice, this.act);
  }

  /** Brings the main button into view and puts the keyboard on it. */
  focus(): void {
    this.main.focus();
  }

  /** Writes a new head. An empty part is hidden. */
  show({ title, lead, notice, action }: Prompt): void {
    this.next = action;
    write(this.title, title);
    write(this.words, lead);
    write(this.notice, notice.text);
    this.notice.dataset.tone = notice.tone;
    this.act.hidden = action === null;
    this.cancel.hidden = !action?.cancel;
    if (action) write(this.main, action.label);
    write(this.cost, action?.cost ?? "");
  }
}

/** Leaves equal text alone, so that a screen reader does not repeat it. */
export function write(place: HTMLElement, text: string): void {
  if (place.textContent !== text) place.textContent = text;
  place.hidden = text === "";
}
