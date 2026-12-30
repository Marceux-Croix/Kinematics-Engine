/** The row of screens in the masthead. */

import { button } from "./elements";
import { icon } from "./icons";

/** The buttons that switch between the screens. */
export class ScreenTabs {
  private readonly tabs = new Map<string, HTMLButtonElement>();

  /** `show` is called with the name of the pressed screen. */
  constructor(container: HTMLElement, names: string[], show: (name: string) => void) {
    for (const name of names) {
      const tab = button(name, () => show(name), "");
      this.tabs.set(name, tab);
      container.append(tab);
    }
  }

  /** Marks the screen that is open and brings its button into view. */
  open(name: string): void {
    for (const [other, tab] of this.tabs) {
      if (other === name) {
        tab.setAttribute("aria-current", "page");
        tab.scrollIntoView({ block: "nearest", inline: "nearest" });
      } else tab.removeAttribute("aria-current");
    }
  }

  /** Puts a check mark on a screen whose work is done. */
  setDone(name: string, isDone: boolean): void {
    const tab = this.tabs.get(name);
    const mark = tab?.querySelector("svg");
    if (isDone && !mark) tab?.append(icon("check"));
    if (!isDone) mark?.remove();
  }
}
