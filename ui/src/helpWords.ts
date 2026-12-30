/** The words of the helps about joints and facts. */

import type { Advice, Fact, Relation } from "./helpsProtocol";
import type { Mechanism } from "./protocol";

/** The name of a joint. The user counts from 1. */
export const jointName = (model: Mechanism | null, joint: number): string =>
  model?.joints[joint]?.name ?? `joint ${joint + 1}`;

/** The three relations, in the order of their choices. */
export const RELATIONS: Record<Relation, { choice: string; says: string }> = {
  parallel: { choice: "Parallel", says: "are parallel" },
  right_angle: { choice: "Right angle", says: "are at a right angle" },
  meeting: { choice: "Axes meet", says: "meet" },
};

/** What the program does in a second look (a joint number), at the table or in a weighing. */
export function watchTitle(target: number | "table" | "weigh", model: Mechanism | null): string {
  if (target === "weigh") return "Weighing the parts";
  return target === "table" ? "Touching the table" : `Looking at ${jointName(model, target)}`;
}

/** One line that says what a fact is. */
export function factTitle(fact: Fact, model: Mechanism | null): string {
  const name = (joint: number) => jointName(model, joint);
  switch (fact.kind) {
    case "length": {
      const [a, b] = fact.joints.map(name);
      return `Distance from ${a} to ${b}: ${fact.millimeters}\u00a0mm`;
    }
    case "relation": {
      const [a, b] = fact.joints.map(name);
      return `Axes of ${a} and ${b} ${RELATIONS[fact.relation].says}`;
    }
    case "table":
      return `Touches of the table: ${fact.contacts} contacts`;
    case "mark":
      return `Mark for ${name(fact.joint)}: ${fact.touches} ${fact.touches === 1 ? "touch" : "touches"}`;
  }
}

/** The words on the button of the advice, or null when there is nothing to do. */
export function adviceButton(advice: Advice, model: Mechanism | null): string | null {
  switch (advice.kind) {
    case "nothing":
      return null;
    case "touch_table":
      return "Touch the table";
    case "look_at_joint":
      return `Look again at ${jointName(model, advice.joint)}`;
    case "measure_length":
      return "Enter the distance";
    case "touch_mark":
      return "Touch a mark";
    case "state_relation":
      return "Say how the axes lie";
  }
}
