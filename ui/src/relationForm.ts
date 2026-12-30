/** Takes how the axes of two joints lie to each other. */

import { button, make } from "./elements";
import type { Relation } from "./helpsProtocol";
import { RELATIONS } from "./helpWords";
import { JointSelect, pickable } from "./jointSelect";
import type { Hello, Mechanism, Send } from "./protocol";
import { relationDrawing } from "./relationDrawing";

/** The form for a relation. */
export class RelationForm {
  readonly element = make("form", { className: "help-form" });
  private readonly first: JointSelect;
  private readonly second: JointSelect;
  private readonly radios = new Map<Relation, HTMLInputElement>();
  private readonly add = button("Add this fact", () => this.submit());
  private model: Mechanism | null = null;
  private advised = "";

  /** `send` passes a command to the program; `changed` runs when another joint is picked. */
  constructor(
    private readonly send: Send,
    changed: () => void,
  ) {
    const pick = () => {
      this.check();
      changed();
    };
    this.first = new JointSelect("Joint", pick);
    this.second = new JointSelect("And joint", pick);
    const choices = (Object.keys(RELATIONS) as Relation[]).map((relation) => {
      const radio = make("input", { type: "radio", name: "relation", value: relation });
      radio.addEventListener("change", () => this.check());
      this.radios.set(relation, radio);
      return make("label", {}, radio, relationDrawing(relation), RELATIONS[relation].choice);
    });
    this.element.addEventListener("submit", (event) => {
      event.preventDefault();
      this.submit();
    });
    this.element.append(
      make("p", { className: "dim" }, "Say this only if you know it from how the machine was made."),
      this.first.element,
      this.second.element,
      make("fieldset", { className: "choices" }, make("legend", {}, "Their axes"), ...choices),
      make("div", { className: "row" }, this.add),
    );
    this.check();
  }

  /** The two picked joints, or null when they are not two different ones. */
  get joints(): [number, number] | null {
    const [a, b] = [this.first.joint, this.second.joint];
    return a === null || b === null || a === b ? null : [a, b];
  }

  focus(): void {
    this.radios.get("parallel")!.focus();
  }

  hello({ model, helps: { advice } }: Hello): void {
    this.model = model;
    const moving = pickable(model, "moving");
    this.first.offer(model, moving, moving[0]);
    this.second.offer(model, moving, moving[1]);
    const advised = advice.kind === "state_relation" ? advice.joints.join() : "";
    if (advised !== this.advised && advice.kind === "state_relation") {
      this.first.pick(advice.joints[0]);
      this.second.pick(advice.joints[1]);
    }
    this.advised = advised;
    this.check();
  }

  private get choice(): Relation | undefined {
    return [...this.radios].find(([, radio]) => radio.checked)?.[0];
  }

  /** A sliding joint has no line, so its axis cannot meet another one. */
  private check(): void {
    const turning = pickable(this.model, "turning");
    const meet = this.radios.get("meeting")!;
    meet.disabled = this.joints?.some((joint) => !turning.includes(joint)) ?? false;
    if (meet.disabled) meet.checked = false;
    this.add.disabled = !this.joints || !this.choice;
  }

  private submit(): void {
    const [joints, relation] = [this.joints, this.choice];
    if (!joints || !relation) return;
    this.send({ type: "add_relation", joints, relation });
    this.radios.get(relation)!.checked = false;
    this.check();
  }
}
