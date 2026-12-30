/** The words for an output or input and its value. */

import type { Channel } from "./protocol";

/** Returns the name of an output or input for the screen, for example "Heat (nozzle)". */
export function channelName({ id, quantity }: Channel): string {
  return `${quantity.charAt(0).toUpperCase()}${quantity.slice(1)} (${id})`;
}

/** Returns a value with its unit as text, or "No value" when there is none. */
export function channelValue({ unit }: Channel, value: number | null | undefined): string {
  if (value === null || value === undefined) return "No value";
  // A share of the full power reads best in percent.
  return unit === "fraction" ? `${Math.round(100 * value)} %` : `${value.toFixed(1)} ${unit}`;
}
