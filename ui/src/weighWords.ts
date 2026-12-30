/** The words of the weighing. */

import type { Mechanism } from "./protocol";
import type { PartWeighed, SegmentWeight } from "./weighProtocol";
import { SAFETY_CHECK } from "./words";

/** The names of these links, such as "upper arm and hand". The base is link 0. */
export const partNames = (model: Mechanism | null, links: number[]): string =>
  links.map((link) => model?.links[link]?.name ?? `part ${link}`).join(" and ");

const grams = (value: number) => `${value < 10 ? value.toFixed(1) : Math.round(value)}\u00a0g`;
const percent = (share: number) => `${Math.round(share * 100)}%`;

/** The value of a segment or a part with its usual error, or null when there is none. */
function value(entry: SegmentWeight | PartWeighed): string | null {
  if (entry.grams !== null) {
    const error = entry.error_grams;
    return grams(entry.grams) + (error === null ? "" : `, usual error ${grams(error)}`);
  }
  if (entry.share === null) return null;
  const error = "error_share" in entry ? entry.error_share : null;
  const spread = error === null ? "" : `, usual error ${percent(error)}`;
  return `${percent(entry.share)} of the weight of all parts${spread} (in proportion only)`;
}

/** What one segment told. */
export function segmentLine(entry: SegmentWeight): string {
  const told = value(entry);
  if (told === null) return `Weight: ${entry.reason ?? "the readings cannot tell it"}.`;
  return entry.reason ? `${told}. Note: ${entry.reason}.` : `${told}.`;
}

/** The estimate of one part. */
export function partLine(part: PartWeighed): string {
  const told = value(part) ?? "no value";
  return `${told}. ${part.guess ? "Only a guess" : "An estimate"}: ${part.reason}.`;
}

/** The question before the machine moves to weigh its parts. */
export function weighQuestion(knownGrams: number | null): string {
  const weight =
    knownGrams === null
      ? ""
      : ` The program asks you to fasten the ${grams(knownGrams)} weight near the tip, and later to take it off.`;
  return `The machine moves each joint, slowly and with low force, to find the weight of its parts.${weight} ${SAFETY_CHECK}`;
}

/** What the person must do while the program waits. */
export const fastenQuestion = (on: boolean, knownGrams: number | null): string => {
  const weight = knownGrams === null ? "known weight" : `${grams(knownGrams)} weight`;
  return on
    ? `The machine holds still. Fasten the ${weight} tightly near the tip, then step back. The machine moves again when you confirm.`
    : `The machine holds still. Take the ${weight} off, then step back. The machine moves again when you confirm.`;
};
