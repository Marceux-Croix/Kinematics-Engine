/** Takes one measured distance between the axes of two joints. The first one gives the model
 * its size. */

import { button, drawer, make, numberField } from "./elements";
import { JointSelect, pickable } from "./jointSelect";
import type { Hello, Send } from "./protocol";
import { scaleOf } from "./units";

/** The usual error of a ruler, in millimeters. */
const RULER = 1;

/** The form for a length. */
export class LengthForm {
  readonly element = make("form", { className: "help-form", noValidate: true });
  private readonly from: JointSelect;
  private readonly to: JointSelect;
  private readonly distance = numberField("Distance", 0, "mm");
  private readonly ruler = numberField("Ruler error", RULER, "mm");
  private readonly estimate = make("p", { className: "dim" });
  private readonly problem = make("p", { className: "problem", role: "alert", hidden: true });
  private readonly add = button("Add the length", () => this.submit());
  private hello_: Hello | null = null;
  private advised = "";

  /** `send` passes a command to the program; `changed` runs when another joint is picked. */
  constructor(
    private readonly send: Send,
    private readonly changed: () => void,
  ) {
    const pick = () => {
      this.showEstimate();
      this.changed();
    };
    this.from = new JointSelect("From", pick);
    this.to = new JointSelect("To", pick);
    this.distance.input.value = "";
    this.element.addEventListener("submit", (event) => {
      event.preventDefault();
      this.submit();
    });
    this.element.append(
      make("h2", {}, "Size of the machine"),
      make("p", { className: "dim" }, "Measure from the center line of one joint to the center line of the other."),
      this.from.element,
      this.to.element,
      this.distance.field,
      this.estimate,
      drawer("More", this.ruler.field),
      this.problem,
      make("div", { className: "row" }, this.add),
    );
  }

  /** The two picked joints, or null when they are not two different ones. */
  get joints(): [number, number] | null {
    const [a, b] = [this.from.joint, this.to.joint];
    return a === null || b === null || a === b ? null : [a, b];
  }

  /** Hides the button when the screen's main button does its work. */
  set isMain(isMain: boolean) {
    this.add.parentElement!.hidden = isMain;
    this.element.querySelector("h2")!.hidden = !isMain;
  }

  /** Puts the cursor in the field for the distance. */
  focus(): void {
    this.distance.input.focus();
  }

  hello(message: Hello): void {
    this.hello_ = message;
    const { model, measurable, helps } = message;
    const turning = pickable(model, "turning");
    // An error of the ruler counts least on the longest distance.
    const longest = [...measurable].sort((a, b) => b.distance - a.distance)[0]?.joints;
    const [a, b] = longest ?? [turning[0], turning[1]];
    this.from.offer(model, turning, a);
    this.to.offer(model, turning, b);
    const { advice } = helps;
    const advised = advice.kind === "measure_length" ? advice.joints.join() : "";
    if (advised && advised !== this.advised && advice.kind === "measure_length") {
      this.from.pick(advice.joints[0]);
      this.to.pick(advice.joints[1]);
    }
    this.advised = advised;
    this.showEstimate();
  }

  /** Sends the length, or says what is missing. */
  submit(): void {
    const joints = this.joints;
    const millimeters = this.distance.input.valueAsNumber;
    const error = this.ruler.input.valueAsNumber;
    const wrong = !joints
      ? "Choose two different joints."
      : !(millimeters > 0)
        ? "Enter the distance in millimeters."
        : !(error > 0)
          ? "The ruler error must be more than zero."
          : "";
    this.problem.textContent = wrong;
    this.problem.hidden = !wrong;
    if (wrong || !joints) return;
    // The first length sets the size at once. It must be a distance that the model can give.
    const isFirst = !scaleOf(this.hello_?.model ?? null) && this.measured(joints) !== undefined;
    if (isFirst) this.send({ type: "set_length", joints, millimeters });
    if (!isFirst || error !== RULER) this.send({ type: "add_length", joints, millimeters, error });
    this.distance.input.value = "";
  }

  /** The distance of the model between these joints, in units of the model. */
  private measured([a, b]: [number, number]): number | undefined {
    return this.hello_?.measurable.find(
      ({ joints }) => joints.includes(a) && joints.includes(b),
    )?.distance;
  }

  private showEstimate(): void {
    const scale = scaleOf(this.hello_?.model ?? null);
    const joints = this.joints;
    const distance = joints && this.measured(joints);
    this.estimate.textContent =
      scale && distance ? `The model says about ${Math.round(distance * scale)} mm.` : "";
    this.estimate.hidden = !this.estimate.textContent;
  }
}
