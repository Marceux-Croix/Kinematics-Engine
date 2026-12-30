/** The screen on which the user programs a motion, step by step. */

import { button, drawer, make } from "../elements";
import { icon, type IconName } from "../icons";
import type { ArmState, Hello, Send, Sequence, Step } from "../protocol";
import { add, change, describe, move, remove } from "../steps";
import { SAFETY_CHECK } from "../words";
import type { MainAction, Panel } from "./panel";

/** The Sequence screen. */
export class SequencePanel implements Panel {
  readonly name = "Sequence";
  readonly needsModel = true;
  readonly showsRanges = false;
  readonly hint = "Drag the ball or a part, then add the position as a step.";
  readonly element = make("div");
  private readonly title = make("input", { type: "text", maxLength: 60, ariaLabel: "Name of the sequence", className: "title-field" });
  private readonly list = make("ol", { className: "steps" });
  private readonly run = button("Run", () => this.setAsking(true));
  private readonly guide = button("Show a motion by hand", () => this.send({ type: "guide" }));
  private readonly saved = make("div", { className: "row" });
  private readonly empty = make("p", { className: "dim" }, "There are no steps yet.");
  private readonly grip = make("div", { className: "row" });
  private readonly tipStep = button("Tip at this place", () =>
    this.send({ type: "add_step", name: null, tip: true }),
  );
  /** Whether the screen asks if the area is clear before a run. */
  private isAsking = false;
  /** The sequence as the program last sent it. */
  private sequence: Sequence = { name: "", model: "", steps: [] };

  constructor(
    private readonly send: Send,
    /** Called when the main action changes without a message from the program. */
    private readonly changed: () => void,
  ) {
    this.title.addEventListener("change", () => {
      this.set({ ...this.sequence, name: this.title.value.trim() });
    });
    const step = (made: Step) => () => this.set(add(this.sequence, made));
    this.grip.append(
      button("Open the grip", step({ name: "Open", do: "gripper", open: true })),
      button("Close the grip", step({ name: "Close", do: "gripper", open: false })),
    );
    const row = (...children: Node[]) => make("div", { className: "row" }, ...children);
    this.element.append(
      make(
        "div",
        { className: "block" },
        row(this.title, this.run),
        this.list,
        this.empty,
        row(this.guide),
      ),
      drawer(
        "More steps",
        row(
          this.tipStep,
          button("Wait", step({ name: "Wait", do: "wait", seconds: 1 })),
          button("Repeat", () => this.addRepeat()),
        ),
        this.grip,
      ),
      drawer(
        "Check, save and open",
        row(
          button("Check every step", () => send({ type: "check_sequence" })),
          button("Save", () => send({ type: "save_sequence" })),
        ),
        this.saved,
      ),
    );
  }

  /** Returns the title and text, for editing, running and guiding by hand. */
  head({ mode, running }: ArmState, { sequence }: Hello) {
    if (running && running.step !== null) {
      const count = sequence.steps.length;
      const place = `Step ${running.step + 1}`;
      const name = sequence.steps[running.step]?.name;
      return {
        title: running.paused ? "The sequence is paused" : "The sequence runs",
        lead: `${place} of ${count}${name && name !== place ? `: ${name}` : ""}`,
      };
    }
    if (mode === "guiding") {
      return {
        title: "Move the machine with your hand",
        lead: "It holds itself up and records the path. Press the button below when the motion is complete.",
      };
    }
    return {
      title: "Build a sequence",
      lead: "Move the machine to a position, then add it. Run plays all steps in order.",
    };
  }

  /** Draws the steps and the saved sequences again. */
  hello({ sequence, saved, problem, model }: Hello): void {
    this.sequence = sequence;
    if (document.activeElement !== this.title) this.title.value = sequence.name;
    this.grip.hidden = !model?.gripper;
    this.list.replaceChildren(
      ...sequence.steps.map((step, index) => this.row(step, index, problem)),
    );
    this.empty.hidden = sequence.steps.length > 0;
    this.saved.replaceChildren(
      ...saved.map((name) =>
        button(`Open ${name}`, () => this.send({ type: "open_sequence", name })),
      ),
    );
  }

  /** Marks the running step and locks the buttons that are not possible now. */
  state(state: ArmState): void {
    const { running, mode } = state;
    this.tipStep.textContent = state.tips.length > 1 ? "Tips at this place" : "Tip at this place";
    const step = running?.step ?? null;
    [...this.list.children].forEach((row, index) => row.classList.toggle("now", index === step));
    this.run.disabled = this.sequence.steps.length === 0 || mode !== "ready" || state.busy;
    this.guide.hidden = mode === "guiding";
    this.guide.disabled = mode !== "ready" || state.busy;
    if (mode !== "ready" || state.busy) this.isAsking = false;
    this.run.hidden = step !== null || this.isAsking;
  }

  /** Returns the main button: pause, keep the motion, run, or add the present position. */
  action({ mode, busy, running }: ArmState, { model }: Hello): MainAction | null {
    if (running && running.step !== null) {
      const { paused } = running;
      return { label: paused ? "Go on" : "Pause", command: { type: "pause", paused: !paused } };
    }
    if (mode === "guiding") return { label: "Keep this motion", command: { type: "end_guide" } };
    if (busy || !model) return null;
    if (this.isAsking) {
      return {
        label: "The area is clear. Run",
        ask: SAFETY_CHECK,
        act: () => this.runNow(),
        cancel: () => this.setAsking(false),
      };
    }
    return { label: "Add this position", command: { type: "add_step", name: null, tip: false } };
  }

  /** Makes the list item of one step. `problem` names a step that is not possible. */
  private row(step: Step, index: number, problem: Hello["problem"]): HTMLLIElement {
    const name = make("input", { type: "text", value: step.name, ariaLabel: `Name of step ${index + 1}` });
    name.addEventListener("change", () => {
      this.set(change(this.sequence, index, { ...step, name: name.value }));
    });
    const tool = (picture: IconName, what: string, act: () => void) => {
      const small = button("", act, "btn square bare");
      small.append(icon(picture));
      small.ariaLabel = small.title = `${what} ${step.name}`;
      return small;
    };
    const item = make(
      "li",
      {},
      make("span", { className: "number" }, String(index + 1)),
      name,
      make(
        "div",
        { className: "tools" },
        tool("up", "Move up", () => this.set(move(this.sequence, index, -1))),
        tool("down", "Move down", () => this.set(move(this.sequence, index, 1))),
        tool("close", "Delete", () => this.set(remove(this.sequence, index))),
      ),
      this.detail(step, index),
    );
    if (problem?.[0] === index) {
      item.append(make("p", { className: "wrong" }, `Not possible: ${problem[1]}.`));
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

  /** Sends the changed sequence to the program, which answers with a hello message. */
  private set(sequence: Sequence): void {
    this.send({ type: "set_sequence", sequence });
  }

  /** Adds a step that repeats all the steps before it once. */
  private addRepeat(): void {
    const last = Math.max(1, this.sequence.steps.length);
    this.set(add(this.sequence, { name: "Again", do: "repeat", last, times: 1 }));
  }

  /** Starts or ends the question before a run. */
  private setAsking(isAsking: boolean): void {
    this.isAsking = isAsking;
    this.run.hidden = isAsking;
    this.changed();
  }

  /** The question stays until the machine moves, so that a second click does nothing else. */
  private runNow(): void {
    this.send({ type: "run_sequence", area_is_clear: true });
  }
}
