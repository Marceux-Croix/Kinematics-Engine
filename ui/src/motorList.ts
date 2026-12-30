/** Shows every motor that was found, with its movement in the last minute. */

import { make } from "./elements";
import { SVG } from "./icons";
import { MotorTrace } from "./motorTrace";
import type { Motor } from "./protocol";

/** Size of the small graph of each motor, in the units of its drawing. */
const WIDTH = 200;
const HEIGHT = 20;

/** The elements of one motor's row. */
interface Row {
  item: HTMLLIElement;
  path: SVGPathElement;
  heat: HTMLElement;
}

/** The list of motors with their graphs, beside the pictures. */
export class MotorList {
  readonly element = make("section", { className: "motors", ariaLabel: "Motors" });
  private readonly list = make("ol");
  private readonly trace = new MotorTrace();
  private readonly notes = make("ul", { className: "notes", ariaLabel: "Also on this machine" });
  private rows: Row[] = [];
  /** The motor names as text, to notice a change. */
  private shown = "";

  constructor() {
    this.element.append(make("h2", {}, "Motors in the last minute"), this.list, this.notes);
  }

  /** Adds the newest positions (at time `now` in milliseconds) and draws the graphs and
   * temperatures. */
  update(motors: Motor[], now: number): void {
    const names = motors.map(({ id }) => id).join("\n");
    if (names !== this.shown) this.setMotors(motors, names);
    if (!this.trace.push(now, motors.map(({ position }) => position ?? null))) return;
    this.rows.forEach(({ item, path, heat }, motor) => {
      path.setAttribute("d", this.trace.path(motor, WIDTH, HEIGHT));
      item.classList.toggle("moves", this.trace.isMoving(motor));
      const degrees = motors[motor]?.temperature_celsius;
      heat.textContent = degrees == null ? "" : `${degrees.toFixed(0)} \u00b0C`;
    });
  }

  /** What has no part in the 3D view. */
  setNotes(lines: string[]): void {
    this.notes.replaceChildren(...lines.map((line) => make("li", {}, line)));
  }

  /** Makes one row per motor. */
  private setMotors(motors: Motor[], names: string): void {
    this.shown = names;
    this.rows = motors.map(({ id }) => {
      const drawing = document.createElementNS(SVG, "svg");
      drawing.setAttribute("viewBox", `0 0 ${WIDTH} ${HEIGHT}`);
      drawing.setAttribute("preserveAspectRatio", "none");
      drawing.setAttribute("aria-hidden", "true");
      const path = document.createElementNS(SVG, "path");
      drawing.append(path);
      const heat = make("span", { className: "heat" });
      const name = make("span", { className: "id", title: `Motor ${id}` }, id);
      return { item: make("li", {}, name, drawing, heat), path, heat };
    });
    this.list.replaceChildren(...this.rows.map(({ item }) => item));
  }
}
