/** Draws a machine's links as lines on a picture. */

import { ON_PICTURE, ON_PICTURE_EDGE } from "./colors";
import type { DraftLine } from "./protocol";

/** How much of the picture shows through a line whose joint is not known. */
const GUESSED = 0.5;

/** Draws each link as a line with a dot at its first end. Links of unknown joints come first and
 * are pale. */
export function drawLinks(
  context: CanvasRenderingContext2D,
  canvas: { width: number; height: number },
  lines: DraftLine[],
): void {
  // The line keeps its width in relation to the picture.
  const width = canvas.width / 200;
  context.lineCap = "round";
  for (const known of [false, true]) {
    const ends = lines
      .filter((line) => line.known === known)
      .map((line) => line.ends.map(([x, y]) => [x * canvas.width, y * canvas.height] as const));
    if (ends.length === 0) continue;
    context.globalAlpha = known ? 1 : GUESSED;
    for (const [color, more] of [[ON_PICTURE_EDGE, width], [ON_PICTURE, 0]] as const) {
      context.strokeStyle = context.fillStyle = color;
      context.lineWidth = width + more;
      context.beginPath();
      for (const [from, to] of ends) {
        context.moveTo(...from!);
        context.lineTo(...to!);
      }
      context.stroke();
      for (const [from] of ends) {
        context.beginPath();
        context.arc(...from!, width * 1.6 + more / 2, 0, 2 * Math.PI);
        context.fill();
      }
    }
    context.fillStyle = "#fff";
    for (const [from] of ends) {
      context.beginPath();
      context.arc(...from!, width * 0.8, 0, 2 * Math.PI);
      context.fill();
    }
  }
  context.globalAlpha = 1;
}
