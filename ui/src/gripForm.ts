/** Lets the user name the joint that opens and closes the gripper, if there is one. */

import { button, make, numberField } from "./elements";
import type { Hello, Send } from "./protocol";
import { jointUnit, scaleOf, type Unit } from "./units";

/** The "Grip" drawer on the Model screen. */
export class GripForm {
  readonly element = make("div", { className: "drawer" });

  /** `send` passes a command to the program. */
  constructor(private readonly send: Send) {}

  /** Builds the form again from the model. */
  hello({ model }: Hello): void {
    const joints = model?.joints ?? [];
    const now = model?.gripper;
    const choice = make(
      "select",
      {},
      make("option", { value: "" }, "None"),
      ...joints.map(({ name }, index) => make("option", { value: String(index) }, name)),
    );
    choice.value = now ? String(now.joint) : "";
    const ends = make("div", { className: "drawer" });
    let open = () => 0;
    let closed = () => 0;
    const showEnds = () => {
      const index = Number(choice.value);
      const joint = choice.value === "" ? undefined : joints[index];
      ends.replaceChildren();
      if (!joint) return;
      const unit = jointUnit(joint, scaleOf(model));
      const own = now?.joint === index ? now : null;
      const [low, high] = joint.range.value;
      const opened = this.end("Open at", own?.open ?? high, unit);
      const shut = this.end("Closed at", own?.closed ?? low, unit);
      open = () => within(opened.read(), low, high);
      closed = () => within(shut.read(), low, high);
      ends.append(opened.field, shut.field);
    };
    choice.addEventListener("change", showEnds);
    showEnds();
    const set = () => {
      const joint = choice.value === "" ? null : Number(choice.value);
      this.send({ type: "set_gripper", joint, open: joint === null ? 0 : open(), closed: joint === null ? 0 : closed() });
    };
    this.element.replaceChildren(
      make("p", { className: "dim" }, "Name a joint that opens and closes. Drive and Sequence then have buttons for it."),
      make("label", { className: "field" }, "Joint", choice),
      ends,
      make("div", { className: "row" }, button("Set grip", set)),
    );
  }

  /** Makes the field for one end of the grip. `read` gives the typed number in units of the
   * model. */
  private end(label: string, value: number, unit: Unit) {
    const digits = 10 ** (unit.digits + 1);
    const shown = Math.round(value * unit.factor * digits) / digits;
    const { field, input } = numberField(label, shown, unit.symbol.trim());
    return { field, read: () => input.valueAsNumber / unit.factor };
  }
}

/** The shown number is rounded, so an end of the range can come out just past it. */
export function within(value: number, low: number, high: number): number {
  const slack = (high - low) * 0.01;
  if (value < low && value > low - slack) return low;
  if (value > high && value < high + slack) return high;
  return value;
}
