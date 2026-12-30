/** What the program knows of a joint, in words. It never hides a doubt. */

import type { Joint, Mechanism } from "./protocol";
import { jointUnit, scaleOf, write } from "./units";

/** The words about one joint. */
export interface JointFacts {
  /** The name of the joint. */
  name: string;
  /** How the joint moves, such as "Turns". */
  kind: string;
  /** The two ends of the movement, with the unit. */
  range: string;
  /** How exact the axis is, or that it is not known. */
  sure: string;
  /** Whether the axis (the line that the joint turns about or slides along) is known. */
  isKnown: boolean;
  /** Why something is not known. */
  reason: string;
}

/** The words for each type of motion. */
const KINDS = { rotating: "Turns", sliding: "Slides", fixed: "Does not move" };

/** Puts what the program knows of a joint into words. `scale` is millimeters per unit of the model,
 * when the user has set a size. */
export function jointFacts(joint: Joint, scale: number | undefined): JointFacts {
  const { name, kind, axis, range } = joint;
  const isKnown = axis.status !== "unknown";
  const unit = jointUnit(joint, scale);
  const [low, high] = range.value;
  const error = ((axis.deviation ?? 0) * 180) / Math.PI;
  const reasons = [isKnown ? undefined : axis.reason, range.reason];
  return {
    name,
    kind: kind.status === "unknown" ? "Type of motion not learned" : KINDS[kind.value],
    range: `${write(unit, low)} to ${write(unit, high)}`,
    sure: isKnown ? `Axis \u00b1${error.toFixed(1)}\u00b0` : "Not learned",
    isKnown,
    reason: reasons.filter(Boolean).map((reason) => sentence(reason!)).join(" "),
  };
}

/** Starts the words with a capital letter and ends them with a period. */
export function sentence(words: string): string {
  const text = words.charAt(0).toUpperCase() + words.slice(1);
  return /[.!?]$/.test(text) ? text : `${text}.`;
}

/** One sentence with the count, for example "5 of 6 joints are learned." */
export function summary(model: Mechanism): string {
  const all = model.joints.map((joint) => jointFacts(joint, scaleOf(model)));
  const known = all.filter(({ isKnown }) => isKnown).length;
  if (known === all.length) {
    return known === 1 ? "The one joint is learned." : `All ${known} joints are learned.`;
  }
  return `${known} of ${all.length} joints ${known === 1 ? "is" : "are"} learned. The list gives the reason for the others.`;
}
