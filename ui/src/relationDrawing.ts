/** A tiny drawing of how two axes lie to each other. */

import type { Relation } from "./helpsProtocol";
import { SVG } from "./icons";

/** The two axes of each relation, and its sign. */
const PATHS: Record<Relation, [axes: string, sign: string]> = {
  parallel: ["M9 26L19 4M21 26L31 4", ""],
  right_angle: ["M9 4V24H35", "M9 17H16V24"],
  meeting: ["M8 26L32 4M8 4L32 26", "M20 15h.01"],
};

/** Makes the drawing. It takes the color of the text. */
export function relationDrawing(relation: Relation): SVGSVGElement {
  const picture = document.createElementNS(SVG, "svg");
  picture.setAttribute("viewBox", "0 0 40 30");
  picture.setAttribute("aria-hidden", "true");
  PATHS[relation].forEach((shape, part) => {
    const path = document.createElementNS(SVG, "path");
    path.setAttribute("d", shape);
    path.setAttribute("class", part === 0 ? "axes" : `sign ${relation}`);
    picture.append(path);
  });
  return picture;
}
