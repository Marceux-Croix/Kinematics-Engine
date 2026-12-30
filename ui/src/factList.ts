/** One row per learned joint: its dial, its range and how sure the program is. */

import { Dial } from "./dial";
import { button, make } from "./elements";
import { jointFacts } from "./jointFacts";
import type { Mechanism } from "./protocol";
import { scaleOf } from "./units";

/** The list of learned joints on the Learn and Model screens. */
export class FactList {
  readonly element = make("ul", { className: "facts" });
  private dials: Dial[] = [];
  private shown = "";

  /** Makes the rows again, but only when the model changed. */
  setModel(model: Mechanism | null): void {
    const text = JSON.stringify(model);
    if (text === this.shown) return;
    this.shown = text;
    this.offered = "";
    const joints = model?.joints ?? [];
    this.dials = joints.map((joint) => new Dial(joint));
    this.element.replaceChildren(
      ...joints.map((joint, index) => {
        const { name, kind, range, sure, reason } = jointFacts(joint, scaleOf(model));
        const row = make(
          "li",
          {},
          this.dials[index]!.element,
          make("div", {}, make("b", {}, name), make("small", {}, kind)),
          make("div", { className: "numbers" }, range, make("small", {}, sure)),
        );
        if (reason) row.append(make("p", { className: "reason" }, reason));
        return row;
      }),
    );
  }

  private offered = "";

  /** Puts a button with this label on the rows of these joints, and takes it from the others. */
  offer(joints: number[], label: string, pick: (joint: number) => void): void {
    if (joints.join() === this.offered) return;
    this.offered = joints.join();
    [...this.element.children].forEach((row, joint) => {
      row.querySelector("button")?.remove();
      if (!joints.includes(joint)) return;
      const offer = button(label, () => pick(joint));
      offer.ariaLabel = `${label}: ${row.querySelector("b")!.textContent}`;
      row.append(offer);
    });
  }

  /** Moves the dot on each dial. `positions` has one entry per joint; null hides the dot. */
  update(positions: (number | null)[]): void {
    this.dials.forEach((dial, joint) => dial.show(positions[joint] ?? null));
  }
}
