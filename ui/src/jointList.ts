/** One row per joint: its dial, its measured position, a slider, and two buttons that
 * turn the joint while they are held. */

import { Dial } from "./dial";
import { make } from "./elements";
import { heldButton } from "./held";
import { icon } from "./icons";
import { jointFacts } from "./jointFacts";
import type { Mechanism } from "./protocol";
import { jointUnit, scaleOf, write } from "./units";

/** The elements of one joint's row. */
interface Row {
  item: HTMLLIElement;
  dial: Dial;
  reading: HTMLOutputElement;
  slider: HTMLInputElement;
  /** Writes a position as text with its unit. */
  show(position: number): string;
}

/** The callbacks of the sliders and buttons. */
interface Listeners {
  /** The slider of a joint moved to `position`. */
  slide(joint: number, position: number): void;
  /** Called again and again while a button is held; `speed` is -1 or 1. To jog is to move for as
   * long as the button is down. */
  jog(joint: number, speed: number): void;
  /** A button was released. */
  letGo(): void;
}

/** The list of joints with their controls, on the Drive screen. */
export class JointList {
  readonly element = make("ol", { className: "joints" });
  private rows: Row[] = [];
  private shown = "";
  /** The last measured positions, to fill in new rows. */
  private positions: (number | null)[] = [];

  constructor(private readonly on: Listeners) {}

  /** Only a new model makes new rows. A redraw would take a slider or a held button out
   * of the user's hand. */
  setModel(model: Mechanism | null): void {
    const text = JSON.stringify(model);
    if (text === this.shown) return;
    this.shown = text;
    const scale = scaleOf(model);
    this.rows = (model?.joints ?? []).map((joint, index) => {
      const facts = jointFacts(joint, scale);
      const unit = jointUnit(joint, scale);
      const dial = new Dial(joint);
      const reading = make("output");
      const slider = make("input", { type: "range", step: "any", id: `joint-${index}` });
      [slider.min, slider.max] = joint.range.value.map(String) as [string, string];
      slider.addEventListener("input", () => this.on.slide(index, slider.valueAsNumber));
      const turn = (speed: number) => {
        const jog = () => this.on.jog(index, speed);
        const held = heldButton("", jog, () => this.on.letGo());
        held.classList.add("square");
        held.append(icon(speed < 0 ? "minus" : "plus"));
        held.ariaLabel = `${joint.name} ${speed < 0 ? "down" : "up"}, while held`;
        return held;
      };
      const name = make("label", { htmlFor: slider.id }, joint.name);
      const item = make(
        "li",
        {},
        dial.element,
        make("div", {}, name, make("small", {}, facts.range)),
        reading,
        make("div", { className: "turn" }, turn(-1), slider, turn(1)),
      );
      if (facts.reason) item.append(make("p", { className: "reason" }, facts.reason));
      return { item, dial, reading, slider, show: (position) => write(unit, position, 1) };
    });
    this.element.replaceChildren(...this.rows.map((row) => row.item));
    this.update(this.positions, this.positions.map(() => null));
  }

  /** Shows the measured positions. A slider that the user holds toward a goal is not moved. */
  update(positions: (number | null)[], goals: (number | null)[]): void {
    this.positions = positions;
    this.rows.forEach(({ dial, reading, slider, show }, joint) => {
      const position = positions[joint] ?? null;
      reading.value = position === null ? "Not reported" : show(position);
      dial.show(position);
      if (document.activeElement !== slider || (goals[joint] ?? null) === null) {
        slider.value = String(goals[joint] ?? position ?? 0);
      }
    });
  }

  /** Marks the row of the joint that the user drags in the 3D view, or none. */
  hold(joint: number | null): void {
    this.rows.forEach(({ item }, index) => item.classList.toggle("held-now", index === joint));
  }
}
