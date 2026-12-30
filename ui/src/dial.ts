/** A small drawing of a joint: how far it can go, and where it is now. The 3D view
 * draws the same ring around the joint itself. */

import { SVG } from "./icons";
import type { Joint } from "./protocol";

/** Middle and radius of the ring, in the units of the 40 by 40 drawing. */
const CENTER = 20;
const RADIUS = 15;
const FULL = 2 * Math.PI;

/** Returns the point of the ring at `angle` in radians. Zero is at the top, and positive angles
 * go clockwise. */
export function onRing(angle: number): [number, number] {
  return [CENTER + RADIUS * Math.sin(angle), CENTER - RADIUS * Math.cos(angle)];
}

/** Returns an SVG path that follows the ring from angle `low` to angle `high`, in radians. */
export function arc(low: number, high: number): string {
  // A whole turn has equal ends, which SVG would not draw.
  const end = Math.min(high, low + FULL - 0.01);
  const [ax, ay] = onRing(low);
  const [bx, by] = onRing(end);
  const isLong = end - low > Math.PI ? 1 : 0;
  const short = (value: number) => value.toFixed(2);
  return `M${short(ax)} ${short(ay)}A${RADIUS} ${RADIUS} 0 ${isLong} 1 ${short(bx)} ${short(by)}`;
}

/** Returns where a position lies between the two ends, from 0 to 1. Gives 0.5 when the ends
 * are equal. */
export function shareOf(position: number, [low, high]: [number, number]): number {
  return high > low ? Math.min(1, Math.max(0, (position - low) / (high - low))) : 0.5;
}

/** The small drawing of one joint: a ring for a joint that turns, a line for one that slides. */
export class Dial {
  readonly element = document.createElementNS(SVG, "svg");
  private readonly now = this.shape("circle", "now", { r: "3" });

  /** Draws the range of the joint. A joint of unknown axis gets the class "unknown". */
  constructor(private readonly joint: Joint) {
    const { kind, range, axis } = joint;
    this.element.setAttribute("viewBox", "0 0 40 40");
    this.element.setAttribute("class", axis.status === "unknown" ? "dial unknown" : "dial");
    this.element.setAttribute("aria-hidden", "true");
    if (kind.value === "rotating") {
      this.shape("circle", "orbit", { cx: "20", cy: "20", r: String(RADIUS) });
      this.shape("path", "range", { d: arc(...range.value) });
    } else {
      this.shape("path", "orbit", { d: "M2 20H38" });
      if (kind.value === "sliding") this.shape("path", "range", { d: "M6 20H34" });
    }
    this.element.append(this.now);
    this.show(null);
  }

  /** Puts the dot at a joint position (radians or units of length). Null hides it. */
  show(position: number | null): void {
    this.now.style.display = position === null ? "none" : "";
    if (position === null) return;
    const [x, y] =
      this.joint.kind.value === "rotating"
        ? onRing(position)
        : [6 + 28 * shareOf(position, this.joint.range.value), CENTER];
    this.now.setAttribute("cx", x.toFixed(2));
    this.now.setAttribute("cy", y.toFixed(2));
  }

  /** Adds a circle or path with the given CSS class and attributes to the drawing. */
  private shape(tag: "circle" | "path", name: string, set: Record<string, string>): SVGElement {
    const shape = document.createElementNS(SVG, tag);
    shape.setAttribute("class", name);
    for (const [key, value] of Object.entries(set)) shape.setAttribute(key, value);
    this.element.append(shape);
    return shape;
  }
}
