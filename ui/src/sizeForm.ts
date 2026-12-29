/** Asks for the one distance that turns the program's own lengths into millimeters. */

import { make, numberField } from "./elements";
import type { Hello, Send } from "./protocol";
import { scaleOf } from "./units";

export class SizeForm {
  readonly element = make("div", { className: "block" });
  /** Sends the distance, or null when there is nothing to measure. */
  set: (() => void) | null = null;

  constructor(private readonly send: Send) {}

  hello({ measurable, model }: Hello): void {
    this.set = null;
    const scale = scaleOf(model);
    const longest = [...measurable].sort((a, b) => b.distance - a.distance)[0];
    this.element.hidden = !longest || !model;
    if (!longest || !model) return;
    const [a, b] = longest.joints.map((joint) => model.joints[joint]!.name);
    const { field, input } = numberField(
      `From the center of ${a} to the center of ${b}`,
      scale ? Math.round(longest.distance * scale * 10) / 10 : 100,
      "mm",
    );
    const set = () => {
      const millimeters = input.valueAsNumber;
      this.send({ type: "set_length", joints: longest.joints, millimeters });
    };
    input.addEventListener("change", () => scale && set());
    this.set = set;
    this.element.replaceChildren(field);
  }
}
