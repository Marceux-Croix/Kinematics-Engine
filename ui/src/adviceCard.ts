/** Shows the one thing that would help most, with one button. */

import { button, make } from "./elements";
import type { Advice } from "./helpsProtocol";
import { adviceButton } from "./helpWords";
import { icon } from "./icons";
import type { Mechanism } from "./protocol";

/** The card with the advice. */
export class AdviceCard {
  readonly element = make("div", { className: "advice" });
  private readonly words = make("p");
  private readonly main = button("", () => this.advice && this.take(this.advice), "btn wide");
  private readonly done = icon("check");
  private advice: Advice | null = null;

  /** `take` runs when the user presses the button. */
  constructor(private readonly take: (advice: Advice) => void) {
    this.element.append(make("div", { className: "said" }, this.done, this.words), this.main);
  }

  show(advice: Advice, model: Mechanism | null): void {
    this.advice = advice;
    this.words.textContent = advice.text;
    const label = adviceButton(advice, model);
    this.main.textContent = label ?? "";
    this.main.hidden = label === null;
    const isComplete = model?.joints.every(({ axis }) => axis.status !== "unknown") ?? false;
    this.done.style.display = isComplete ? "" : "none";
    this.element.classList.toggle("is-complete", isComplete);
  }
}
