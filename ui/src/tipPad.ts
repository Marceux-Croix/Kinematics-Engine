/** Six buttons that move the tip while they are held. */

import { make } from "./elements";
import { heldButton } from "./held";
import { icon, type IconName } from "./icons";
import type { Direction } from "./upright";

/** Label, icon and direction of each button. */
const DIRECTIONS: [string, IconName, Direction][] = [
  ["Left", "left", "left"],
  ["Right", "right", "right"],
  ["Forward", "up", "forward"],
  ["Back", "down", "back"],
  ["Up", "up", "up"],
  ["Down", "down", "down"],
];

/** Makes the six buttons. `jog` is called again and again while a button is held ("jog": move a
 * little for as long as the button is down), and `letGo` when it is released. */
export function tipPad(jog: (direction: Direction) => void, letGo: () => void): HTMLElement {
  return make(
    "div",
    { className: "pad" },
    ...DIRECTIONS.map(([label, picture, direction]) => {
      const held = heldButton(label, () => jog(direction), letGo);
      held.classList.add(`is-${label.toLowerCase()}`);
      held.ariaLabel = `Tip ${label.toLowerCase()}, while held`;
      held.prepend(icon(picture));
      return held;
    }),
  );
}
