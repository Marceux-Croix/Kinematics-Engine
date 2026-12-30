/** The one place for the optional helps: the advice, what the user told, and the other ways
 * to help. */

import { AdviceCard } from "./adviceCard";
import { button, drawer, make } from "./elements";
import type { FactList } from "./factList";
import { FactsGiven } from "./factsGiven";
import type { Advice } from "./helpsProtocol";
import { jointName } from "./helpWords";
import { pickable } from "./jointSelect";
import { LengthForm } from "./lengthForm";
import type { LookWatch } from "./lookWatch";
import { MarkSteps } from "./markSteps";
import type { ArmState, Hello, Send } from "./protocol";
import { RelationForm } from "./relationForm";
import { scaleOf } from "./units";

/** What the helps need from the window. */
export interface HelpsHooks {
  /** Draws the head of the screen and the 3D view again. */
  redraw(): void;
  /** Takes the user to the question at the head of the screen. */
  confirm(): void;
}

/** A section under "More ways to help". Only one of them is open. */
function section(title: string, ...children: Node[]): HTMLDetailsElement {
  const details = drawer(title, ...children);
  details.name = "help";
  return details;
}

/** The helps block of the Model screen. */
export class HelpsView {
  readonly element = make("section", { className: "helps", hidden: true });
  /** The place above everything else, for the first length, which gives the size. */
  readonly first = make("div", { className: "first-length", hidden: true });
  readonly length: LengthForm;
  private readonly card = new AdviceCard((advice) => this.take(advice));
  private readonly given: FactsGiven;
  private readonly relation: RelationForm;
  private readonly mark: MarkSteps;
  private readonly working = make(
    "p",
    { className: "calculating", role: "status", hidden: true },
    "The program calculates. The old values stay until it is done.",
  );
  private readonly reason = make("p", { className: "dim", hidden: true });
  private readonly progress = make("progress", { max: 1 });
  private readonly doing = make("p", { role: "status" });
  private readonly wait = make("div", { className: "looking", hidden: true }, this.doing, this.progress);
  private readonly calm = make("div", { className: "offers" });
  private readonly sections: Record<"look" | "table" | "mark" | "length" | "relation", HTMLDetailsElement>;
  private readonly more: HTMLDetailsElement;
  private hello_: Hello | null = null;
  private learning: number | null = null;

  /** `send` passes a command to the program; `list` is the joint list of the screen. */
  constructor(
    send: Send,
    private readonly look: LookWatch,
    private readonly list: FactList,
    private readonly hooks: HelpsHooks,
  ) {
    const changed = () => hooks.redraw();
    this.length = new LengthForm(send, changed);
    this.relation = new RelationForm(send, changed);
    this.mark = new MarkSteps(send, changed);
    this.given = new FactsGiven(send);
    this.sections = {
      look: section(
        "Look again at a joint",
        make("p", { className: "dim" }, "The machine moves one joint again and the cameras watch. Choose the joint in the list below."),
      ),
      table: section(
        "Touch the table",
        make("p", { className: "dim" }, "The machine touches the table gently with its tip, in several places. This can make the model a little more exact."),
        make("div", { className: "row" }, button("Touch the table", () => this.ask("table"))),
      ),
      mark: section("Touch a fixed mark", this.mark.element),
      length: section("Measure a length", this.length.element),
      relation: section("Say how two axes lie", this.relation.element),
    };
    for (const each of Object.values(this.sections)) {
      each.addEventListener("toggle", () => {
        this.offerLook();
        hooks.redraw();
      });
    }
    this.more = drawer("More ways to help", ...Object.values(this.sections));
    this.more.classList.add("more");
    this.more.addEventListener("toggle", () => {
      this.offerLook();
      hooks.redraw();
    });
    this.calm.append(this.card.element, this.given.element, this.more);
    this.element.append(make("h2", {}, "Optional help"), this.reason, this.working, this.wait, this.calm);
  }

  hello(message: Hello): void {
    this.hello_ = message;
    const { model, helps } = message;
    this.length.hello(message);
    this.relation.hello(message);
    this.mark.hello(message);
    this.card.show(helps.advice, model);
    this.given.show(helps.facts, model);
    // Without a size, the form for the first length stands at the top of the screen.
    const isFirst = helps.available && !scaleOf(model);
    this.first.hidden = !isFirst;
    this.length.isMain = isFirst;
    const home = isFirst ? this.first : this.sections.length.lastElementChild!;
    if (this.length.element.parentElement !== home) home.append(this.length.element);
    this.sections.length.hidden = isFirst;
    this.show();
  }

  state(state: ArmState): void {
    this.learning = state.learning;
    this.mark.state(state);
    this.show();
  }

  /** The joints that the 3D view marks, for the open form. */
  marks(): number[] {
    if (!this.element.hidden && this.look.joint !== null) return [this.look.joint];
    if (!this.element.hidden && this.look.target === "table") return [];
    if (!this.first.hidden) return this.length.joints ?? [];
    if (this.element.hidden || !this.more.open) return [];
    const { length, relation, mark } = this.sections;
    if (length.open) return this.length.joints ?? [];
    if (relation.open) return this.relation.joints ?? [];
    return mark.open && this.mark.joint !== null ? [this.mark.joint] : [];
  }

  /** Follows the look and shows what belongs to the present moment. */
  show(): void {
    const message = this.hello_;
    if (!message) return;
    const { model, learned, helps } = message;
    // A weighing has its own block, and the helps wait for it.
    const isWeighing = this.look.isRunning && this.look.target === "weigh";
    const isLooking = this.look.isRunning && !isWeighing;
    const isLearned = learned && model !== null && (this.learning === null || isLooking);
    const isUnsure = model?.joints.some(({ axis }) => axis.status === "unknown") ?? false;
    this.element.hidden =
      !isLearned || isWeighing || (!helps.available && !(isUnsure && helps.reason));
    this.reason.hidden = helps.available;
    this.reason.textContent = helps.reason;
    this.working.hidden = !helps.available || !helps.working || isLooking;
    // While the head asks about a look, its button is the only one for it.
    this.card.element.hidden = this.look.phase === "asking";
    this.offerLook();
    this.calm.hidden = !helps.available || isLooking;
    this.wait.hidden = !isLooking;
    if (isLooking) this.showProgress(model);
  }

  private showProgress(model: Hello["model"]): void {
    const { joint, phase } = this.look;
    // `joint` is null at the table.
    const done = phase === "looking" ? (this.learning ?? 0) : 0;
    const share = `${Math.round(done * 100)}%`;
    const name = joint === null ? "the table" : jointName(model, joint);
    let words = "The machine goes back to its first position.";
    if (joint === null) words = `The machine touches the table: ${share}`;
    else if (phase === "looking") words = `The program looks at ${name}: ${share}`;
    this.doing.textContent = words;
    this.progress.value = done;
    this.progress.ariaLabel = joint === null ? "Touch the table" : `Look at ${name}`;
  }

  /** Puts a button on each joint of the list while the user picks one for a look. */
  private offerLook(): void {
    const model = this.hello_?.model ?? null;
    const motored = model?.actuation?.terms.map(({ joint }) => joint);
    const joints = pickable(model, "moving").filter((joint) => motored?.includes(joint) ?? true);
    const isOpen = this.more.open && this.sections.look.open && !this.look.isRunning;
    this.list.offer(isOpen ? joints : [], "Look again", (joint) => this.ask(joint));
  }

  /** Puts the question about a second look or the table at the head of the screen. */
  private ask(target: number | "table"): void {
    this.look.ask(target);
    this.show();
    this.hooks.confirm();
  }

  /** Does what the advice says, or opens its form. */
  private take(advice: Advice): void {
    if (advice.kind === "nothing") return;
    if (advice.kind === "look_at_joint") return this.ask(advice.joint);
    if (advice.kind === "touch_table") return this.ask("table");
    const at = { measure_length: "length", touch_mark: "mark", state_relation: "relation" } as const;
    const name = at[advice.kind];
    const form = { length: this.length, mark: this.mark, relation: this.relation }[name];
    if (name !== "length" || this.first.hidden) {
      this.more.open = true;
      this.sections[name].open = true;
    }
    this.hooks.redraw();
    form.focus();
  }
}
