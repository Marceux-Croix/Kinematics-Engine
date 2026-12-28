/** Draws the sheet of stickers. */

import { pattern } from "./pattern";

const STRIPS = 7;
const COLUMNS = 34;
const ROWS = 5;
const SVG = "http://www.w3.org/2000/svg";

for (let strip = 1; strip <= STRIPS; strip++) {
  const drawing = document.createElementNS(SVG, "svg");
  drawing.setAttribute("viewBox", `0 0 ${COLUMNS} ${ROWS}`);
  const path = document.createElementNS(SVG, "path");
  const cells = pattern(strip, COLUMNS, ROWS).flatMap((row, y) =>
    row.flatMap((black, x) => (black ? [`M${x} ${y}h1v1h-1z`] : [])),
  );
  path.setAttribute("d", cells.join(""));
  drawing.append(path);
  document.getElementById("sheet")!.append(drawing);
}
document.getElementById("print")!.addEventListener("click", () => print());
