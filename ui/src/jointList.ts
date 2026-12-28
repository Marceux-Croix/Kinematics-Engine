/** One row per joint: its name, its measured angle and a slider. */

import type { Mechanism } from "./protocol";

interface Row {
  item: HTMLLIElement;
  reading: HTMLOutputElement;
  slider: HTMLInputElement;
  show(position: number): string;
}

const DEGREES = 180 / Math.PI;

export class JointList {
  private rows: Row[] = [];

  constructor(
    private readonly list: HTMLElement,
    private readonly onSlide: (joint: number, position: number) => void,
  ) {}

  setModel(model: Mechanism | null): void {
    this.rows = (model?.joints ?? []).map((joint, index) => {
      const item = document.createElement("li");
      const label = document.createElement("label");
      const reading = document.createElement("output");
      const slider = document.createElement("input");
      const top = document.createElement("div");
      top.className = "reading";
      label.textContent = joint.name;
      label.htmlFor = slider.id = `joint-${index}`;
      slider.type = "range";
      slider.step = "any";
      [slider.min, slider.max] = joint.range.value.map(String) as [string, string];
      slider.addEventListener("input", () => this.onSlide(index, slider.valueAsNumber));
      top.append(label, reading);
      item.append(top, slider);
      const show = (position: number) =>
        joint.kind.value === "sliding"
          ? position.toFixed(3)
          : `${(position * DEGREES).toFixed(1)}\u00b0`;
      return { item, reading, slider, show };
    });
    this.list.replaceChildren(...this.rows.map((row) => row.item));
  }

  update(positions: (number | null)[], goals: (number | null)[]): void {
    this.rows.forEach(({ reading, slider, show }, joint) => {
      const position = positions[joint] ?? null;
      reading.value = position === null ? "not reported" : show(position);
      if (document.activeElement !== slider || goals[joint] === null) {
        slider.value = String(goals[joint] ?? position ?? 0);
      }
    });
  }

  hold(joint: number | null): void {
    this.rows.forEach(({ item }, index) => item.classList.toggle("held", index === joint));
  }
}
