/** The icons of the window: a 16 px grid with a 1.5 px stroke. */

/** The shape of each icon, as SVG path data. */
const PATHS = {
  check: "M3 8.5l3 3 7-7",
  close: "M4 4l8 8M12 4l-8 8",
  enlarge: "M3 6V3h3M10 3h3v3M13 10v3h-3M6 13H3v-3",
  minus: "M3 8h10",
  plus: "M8 3v10M3 8h10",
  up: "M8 13V3M4 7l4-4 4 4",
  down: "M8 3v10M4 9l4 4 4-4",
  left: "M13 8H3M7 4L3 8l4 4",
  right: "M3 8h10M9 4l4 4-4 4",
};

/** The name of one of the icons. */
export type IconName = keyof typeof PATHS;

/** The XML name space that SVG elements need. */
export const SVG = "http://www.w3.org/2000/svg";

/** Makes the drawing of an icon. It takes the color of the text. */
export function icon(name: IconName): SVGSVGElement {
  const picture = document.createElementNS(SVG, "svg");
  picture.setAttribute("viewBox", "0 0 16 16");
  picture.setAttribute("class", "icon");
  picture.setAttribute("aria-hidden", "true");
  const path = document.createElementNS(SVG, "path");
  path.setAttribute("d", PATHS[name]);
  for (const [key, value] of [
    ["fill", "none"],
    ["stroke", "currentColor"],
    ["stroke-width", "1.5"],
    ["stroke-linecap", "round"],
    ["stroke-linejoin", "round"],
  ] as const) {
    path.setAttribute(key, value);
  }
  picture.append(path);
  return picture;
}
