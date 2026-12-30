/** Lists the boxes that the machine stays away from, and adds one around the tip. */

import { button, make, numberField } from "./elements";
import type { Hello, Send, Triple } from "./protocol";
import { scaleOf } from "./units";

/** The form for boxes that the machine must stay away from. */
export class BoxForm {
  readonly element = make("div", { className: "drawer" });
  /** The present place of the tip in the program's frame, in units of the model. Null when
   * unknown. */
  tip: Triple | null = null;

  /** `send` passes a command to the program. */
  constructor(private readonly send: Send) {}

  /** Builds the size fields and the list of boxes again. Sizes are in millimeters when the model
   * has a size, else in units of the model. */
  hello({ boxes, model }: Hello): void {
    const scale = scaleOf(model);
    const sizes = ["Width", "Depth", "Height"].map((name) =>
      numberField(name, scale ? 80 : 0.1, scale ? "mm" : "units"),
    );
    const add = () => {
      if (!this.tip) return;
      const half = sizes.map(({ input }) => input.valueAsNumber / (scale ?? 1) / 2);
      const corner = (sign: number) => this.tip!.map((at, i) => at + sign * half[i]!) as Triple;
      this.send({ type: "set_boxes", boxes: [...boxes, [corner(-1), corner(1)]] });
    };
    const list = boxes.map((_, index) => {
      const kept = boxes.filter((_, other) => other !== index);
      const remove = button("Remove", () => this.send({ type: "set_boxes", boxes: kept }));
      return make("li", {}, `Box ${index + 1}`, remove);
    });
    const how = "Bring the tip to the middle of the box, add the box, then move away.";
    this.element.replaceChildren(
      make("p", { className: "dim" }, how),
      ...sizes.map(({ field }) => field),
      make("div", { className: "row" }, button("Add a box around the tip", add)),
      make("ul", { className: "boxes drawer" }, ...list),
    );
  }
}
