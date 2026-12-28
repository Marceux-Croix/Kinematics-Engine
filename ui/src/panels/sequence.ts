/** The screen on which the user programs a motion, step by step. */

import { button, drawer, make } from "../elements";
import type { ArmState, Hello, Send, Sequence, Step } from "../protocol";
import { add, change, describe, move, remove } from "../steps";
import type { MainAction, Panel } from "./panel";

export class SequencePanel implements Panel {
  readonly name = "Sequence";
  readonly hint = "Move the arm to a place, then add it as a step.";
  readonly element = make("div");
  private readonly title = make("input", { type: "text", maxLength: 60, ariaLabel: "Name" });
  private readonly list = make("ol", { className: "steps" });
  private readonly run = button("Run", () => this.askToRun());
  private readonly pause = button("Pause", () => this.togglePause());
  private readonly guide = button("Show a motion by hand", () => this.toggleGuide());
  private readonly saved = make("div");
  private readonly gripper = make("span");
  private readonly confirm = make("dialog");
  private sequence: Sequence = { name: "", model: "", steps: [] };
  private now: ArmState | null = null;

  constructor(private readonly send: Send) {
    this.title.addEventListener("change", () => {
      this.set({ ...this.sequence, name: this.title.value.trim() });
    });
    const step = (made: Step) => () => this.set(add(this.sequence, made));
    this.gripper.append(
      button("Open gripper", step({ name: "Open", do: "gripper", open: true })),
      button("Close gripper", step({ name: "Close", do: "gripper", open: false })),
    );
    this.confirm.append(
      make("p", {}, "Check that nobody is near the arm and that you can reach its power switch."),
      make(
        "div",
        { className: "row" },
        button("The area is clear. Run", () => this.runNow(), "main"),
        button("Not now", () => this.confirm.close()),
      ),
    );
    this.element.append(
      this.title,
      this.list,
      make("div", { className: "row" }, this.run, this.pause),
      make("div", { className: "row" }, this.guide),
      drawer(
        "More steps",
        make(
          "div",
          { className: "row" },
          button("Tip at this place", () => send({ type: "add_step", name: null, tip: true })),
          button("Wait", step({ name: "Wait", do: "wait", seconds: 1 })),
          button("Repeat", () => this.addRepeat()),
          this.gripper,
        ),
      ),
      drawer(
        "Check, save and open",
        make(
          "div",
          { className: "row" },
          button("Check every step", () => send({ type: "check_sequence" })),
          button("Save", () => send({ type: "save_sequence" })),
        ),
        this.saved,
      ),
      this.confirm,
    );
  }

  hello({ sequence, saved, problem, model }: Hello): void {
    this.sequence = sequence;
    if (document.activeElement !== this.title) this.title.value = sequence.name;
    this.gripper.hidden = !model?.gripper;
    this.list.replaceChildren(
      ...sequence.steps.map((step, index) => this.row(step, index, problem)),
    );
    this.saved.replaceChildren(
      ...saved.map((name) =>
        button(`Open ${name}`, () => this.send({ type: "open_sequence", name }), "quiet"),
      ),
    );
  }

  state(state: ArmState): void {
    this.now = state;
    const { running, mode } = state;
    const step = running?.step ?? null;
    [...this.list.children].forEach((row, index) => row.classList.toggle("now", index === step));
    this.run.disabled = this.sequence.steps.length === 0 || mode !== "ready" || state.busy;
    this.pause.hidden = step === null;
    this.pause.textContent = running?.paused ? "Go on" : "Pause";
    this.guide.textContent = mode === "guiding" ? "Done, keep this motion" : "Show a motion by hand";
    this.guide.disabled = mode !== "guiding" && (mode !== "ready" || state.busy);
  }

  action({ mode, busy }: ArmState, { model }: Hello): MainAction | null {
    if (mode === "guiding" || busy || !model) return null;
    return { label: "Add this position", command: { type: "add_step", name: null, tip: false } };
  }

  private row(step: Step, index: number, problem: Hello["problem"]): HTMLLIElement {
    const name = make("input", { type: "text", value: step.name, ariaLabel: `Name of step ${index + 1}` });
    name.addEventListener("change", () => {
      this.set(change(this.sequence, index, { ...step, name: name.value }));
    });
    const tool = (label: string, what: string, act: () => void) => {
      const small = button(label, act, "small");
      small.setAttribute("aria-label", `${what} ${step.name}`);
      return small;
    };
    const item = make(
      "li",
      {},
      name,
      tool("\u2191", "Move up", () => this.set(move(this.sequence, index, -1))),
      tool("\u2193", "Move down", () => this.set(move(this.sequence, index, 1))),
      tool("\u00d7", "Delete", () => this.set(remove(this.sequence, index))),
      this.detail(step, index),
    );
    if (problem?.[0] === index) {
      item.classList.add("wrong");
      item.append(make("p", {}, `Not possible: ${problem[1]}.`));
    }
    return item;
  }

  /** What the step does. Its numbers can be changed in place. */
  private detail(step: Step, index: number): HTMLElement {
    const field = (value: number, unit: string, set: (value: number) => Step) => {
      const input = make("input", { type: "number", min: "0", step: "any", value: String(value) });
      input.addEventListener("change", () => {
        const number = input.valueAsNumber;
        if (number >= 0) this.set(change(this.sequence, index, set(number)));
      });
      return make("label", {}, input, ` ${unit}`);
    };
    if (step.do === "wait") {
      const seconds = field(step.seconds, "seconds", (value) => ({ ...step, seconds: value }));
      return make("p", {}, "Wait ", seconds);
    }
    if (step.do === "repeat") {
      const last = field(step.last, "steps before this,", (value) => ({ ...step, last: Math.round(value) }));
      const times = field(step.times, "more times", (value) => ({ ...step, times: Math.round(value) }));
      return make("p", {}, "Repeat the ", last, " ", times);
    }
    return make("p", {}, describe(step));
  }

  private set(sequence: Sequence): void {
    this.send({ type: "set_sequence", sequence });
  }

  private addRepeat(): void {
    const last = Math.max(1, this.sequence.steps.length);
    this.set(add(this.sequence, { name: "Again", do: "repeat", last, times: 1 }));
  }

  private askToRun(): void {
    this.confirm.showModal();
  }

  private runNow(): void {
    this.confirm.close();
    this.send({ type: "run_sequence", area_is_clear: true });
  }

  private togglePause(): void {
    this.send({ type: "pause", paused: !this.now?.running?.paused });
  }

  private toggleGuide(): void {
    this.send({ type: this.now?.mode === "guiding" ? "end_guide" : "guide" });
  }
}
