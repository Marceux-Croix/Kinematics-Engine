/** The first screen: what was found. */

import { make } from "../elements";
import type { ArmState, Hello } from "../protocol";
import type { MainAction, Panel } from "./panel";

export class ConnectPanel implements Panel {
  readonly name = "Connect";
  readonly hint = "The program knows only the motors now. The arm appears here after it has learned itself.";
  readonly element = make("div");
  private readonly found = make("p");

  constructor(private readonly go: (screen: string) => void) {
    const next = "The program found these by itself. Place each camera so that it sees the whole arm.";
    this.element.append(make("h2", { textContent: "Found" }), this.found, make("p", {}, next));
  }

  hello(): void {}

  state({ motors, skeletons }: ArmState): void {
    void skeletons;
    const count = motors.length;
    const words = `${count} ${count === 1 ? "motor" : "motors"}`;
    if (this.found.textContent !== words) this.found.textContent = words;
  }

  action(_: ArmState, { learned }: Hello): MainAction {
    const screen = learned ? "Drive" : "Learn";
    return { label: learned ? "Drive the arm" : "Continue", act: () => this.go(screen) };
  }
}
