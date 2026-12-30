/** Leads the user through the touches of one fixed mark, and counts them. */

import { button, make } from "./elements";
import type { Fact } from "./helpsProtocol";
import { jointName } from "./helpWords";
import { JointSelect, pickable } from "./jointSelect";
import type { ArmState, Hello, Mechanism, Send } from "./protocol";

/** The program needs this many touches, and more are better. */
const LEAST = 2;
const GOOD = 5;
/** After this long without an answer, the button works again. */
const ANSWER_MS = 2000;

/** What the count means, in words. */
export function touchCount(touches: number): string {
  if (touches === 0) return `No touch yet. Make ${LEAST} or more. ${GOOD} is better.`;
  if (touches < LEAST) return "1 touch. One more is necessary.";
  if (touches < GOOD) return `${touches} touches. This is sufficient. ${GOOD} is better.`;
  return `${touches} touches. This is good.`;
}

/** Whether no other part hangs on the part that this joint moves, so its end is the tip. */
export const movesTip = (model: Mechanism | null, joint: number): boolean =>
  !model?.joints.some(({ parent }) => parent === model.joints[joint]?.child);

/** The steps of a mark. */
export class MarkSteps {
  readonly element = make("div", { className: "help-form" });
  private readonly part: JointSelect;
  private readonly steps = make("ol", { className: "touch-steps" });
  private readonly dots = Array.from({ length: GOOD }, () => make("i"));
  private readonly count = make("p", { role: "status" });
  private readonly wait = make("p", { className: "dim", hidden: true }, "Wait until the machine rests.");
  private readonly press = button("", () => this.touch());
  private model: Mechanism | null = null;
  private facts: Fact[] = [];
  private busy = false;
  private sent = false;
  private advised: number | null = null;

  /** `send` passes a command to the program; `changed` runs when another joint is picked. */
  constructor(
    private readonly send: Send,
    changed: () => void,
  ) {
    this.part = new JointSelect("Part that moves with", () => {
      this.show();
      changed();
    });
    this.element.append(
      this.part.element,
      this.steps,
      make("div", { className: "tally" }, make("span", { ariaHidden: "true" }, ...this.dots), this.count),
      this.wait,
      make("div", { className: "row" }, this.press),
    );
  }

  get joint(): number | null {
    return this.part.joint;
  }

  focus(): void {
    this.press.focus();
  }

  hello({ model, helps: { facts, advice } }: Hello): void {
    this.model = model;
    this.facts = facts;
    this.sent = false;
    const moving = pickable(model, "moving");
    const unknown = moving.find((joint) => model!.joints[joint]!.axis.status === "unknown");
    this.part.offer(model, moving, unknown);
    const advised = advice.kind === "touch_mark" ? advice.joint : null;
    if (advised !== null && advised !== this.advised) this.part.pick(advised);
    this.advised = advised;
    this.show();
  }

  state({ busy }: ArmState): void {
    if (busy === this.busy) return;
    this.busy = busy;
    this.show();
  }

  /** The newest mark of the picked joint. */
  private get mark() {
    return this.facts.findLast((fact) => fact.kind === "mark" && fact.joint === this.joint) as
      | Extract<Fact, { kind: "mark" }>
      | undefined;
  }

  private show(): void {
    const joint = this.joint;
    const isTip = joint !== null && movesTip(this.model, joint);
    const spot = isTip ? "tip" : "spot";
    const bring = isTip
      ? "Bring the tip to the mark. Drag the ball in the 3D view, or use the Drive screen."
      : `Choose one spot on the part that ${jointName(this.model, joint ?? 0)} moves. Bring that spot to the mark.`;
    const words = [
      "Put a small mark on the table.",
      bring,
      "Press the button.",
      `Move away. Come back from a different direction with the same ${spot}.`,
    ];
    const text = words.join("\n");
    if (this.steps.dataset.text !== text) {
      this.steps.dataset.text = text;
      this.steps.replaceChildren(...words.map((step) => make("li", {}, step)));
    }
    const touches = this.mark?.touches ?? 0;
    this.dots.forEach((dot, i) => dot.classList.toggle("is-done", i < touches));
    this.count.textContent = touchCount(touches);
    this.press.textContent = `The ${spot} is on the mark`;
    this.wait.hidden = !this.busy;
    this.press.disabled = joint === null || this.busy || this.sent;
  }

  private touch(): void {
    if (this.joint === null) return;
    this.send({ type: "add_touch", joint: this.joint, mark: this.mark?.id ?? null });
    // A second press before the answer would start a second mark.
    this.sent = true;
    this.show();
    setTimeout(() => {
      this.sent = false;
      this.show();
    }, ANSWER_MS);
  }
}
