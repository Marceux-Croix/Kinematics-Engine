/** A labeled list from which the user picks one joint. */

import { make } from "./elements";
import type { Mechanism } from "./protocol";

/** Which joints a help can use: those that move, or only those that turn. */
export type Pickable = "moving" | "turning";

/** The numbers of the joints that can be picked. */
export function pickable(model: Mechanism | null, which: Pickable): number[] {
  return (model?.joints ?? []).flatMap(({ kind }, joint) =>
    kind.value === "fixed" || (which === "turning" && kind.value === "sliding") ? [] : [joint],
  );
}

/** A select of joints. It keeps the choice of the user when the model changes. */
export class JointSelect {
  readonly element: HTMLLabelElement;
  private readonly select = make("select");
  private shown = "";

  constructor(label: string, onChange: () => void) {
    this.element = make("label", { className: "field" }, label, this.select);
    this.select.addEventListener("change", onChange);
  }

  /** The number of the picked joint, or null with none to pick. */
  get joint(): number | null {
    return this.select.value === "" ? null : Number(this.select.value);
  }

  /** Picks this joint, when it is in the list. */
  pick(joint: number): void {
    if (this.select.querySelector(`option[value="${joint}"]`)) this.select.value = String(joint);
  }

  /** Offers these joints. `first` is picked when the user's choice is gone. */
  offer(model: Mechanism | null, joints: number[], first: number | undefined): void {
    const names = joints.map((joint) => model!.joints[joint]!.name);
    const text = JSON.stringify([joints, names]);
    if (text === this.shown) return;
    this.shown = text;
    const before = this.joint;
    this.select.replaceChildren(
      ...joints.map((joint, i) => make("option", { value: String(joint) }, names[i]!)),
    );
    if (first !== undefined) this.pick(first);
    if (before !== null) this.pick(before);
  }
}
