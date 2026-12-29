/** Joint positions in the unit that a person reads. A turning joint has degrees. A
 * sliding joint has millimeters after the user gave a size, and the program's own
 * lengths before that. */

import type { Joint, Mechanism } from "./protocol";

export interface Unit {
  symbol: string;
  /** Shown number for one unit of the model. */
  factor: number;
  digits: number;
}

const DEGREES: Unit = { symbol: "\u00b0", factor: 180 / Math.PI, digits: 0 };

export function lengthUnit(scale: number | undefined): Unit {
  return scale ? { symbol: " mm", factor: scale, digits: 0 } : { symbol: " units", factor: 1, digits: 2 };
}

export const scaleOf = (model: Mechanism | null): number | undefined =>
  model?.millimeters_per_unit?.value;

export function jointUnit(joint: Joint, scale: number | undefined): Unit {
  return joint.kind.value === "sliding" ? lengthUnit(scale) : DEGREES;
}

/** `more` adds digits, for a number that moves live. */
export function write({ symbol, factor, digits }: Unit, value: number, more = 0): string {
  const text = (value * factor).toFixed(digits + more);
  const plain = Number(text) === 0 ? text.replace("-", "") : text;
  return plain.replace("-", "\u2212") + symbol;
}
