/** The first screen: what was found, and how to place the cameras. */

import { make } from "../elements";
import type { ArmState, Hello } from "../protocol";
import type { MainAction, Panel } from "./panel";

const count = (number: number, one: string) => `${number || "No"} ${one}${number === 1 ? "" : "s"}`;

export class ConnectPanel implements Panel {
  readonly name = "Connect";
  readonly needsModel = false;
  readonly showsRanges = true;
  readonly hint = "Turn the view with the mouse.";
  readonly element = make("div");

  constructor(private readonly go: (screen: string) => void) {
    const checks: [string, string][] = [
      // The places that taught the simulated arms best (docs/trials/scene-trial-findings.md).
      [
        "Place the cameras",
        "At most two machine lengths away, and a little higher than the machine, is best. Each picture must show the whole machine, also when it reaches far.",
      ],
      ["Keep the cameras still", "A camera that moves must look again."],
      ["Clear the space", "Every part of the machine will move."],
    ];
    this.element.append(
      make(
        "ol",
        { className: "checks" },
        ...checks.map(([title, words], index) =>
          make(
            "li",
            {},
            make("span", { className: "number" }, String(index + 1)),
            make("div", {}, make("b", {}, title), make("span", { className: "dim" }, words)),
          ),
        ),
      ),
    );
  }

  head({ motors }: ArmState, { cameras, learned }: Hello) {
    const title = `${count(motors.length, "motor")} and ${count(cameras.length, "camera").toLowerCase()} found`;
    if (motors.length === 0) {
      return { title, lead: "Connect the machine and its power, then start the workbench program again." };
    }
    const lead = learned
      ? "The machine knows itself and is ready to move."
      : "That is all the program knows now. It learns the rest by itself. You do not describe the machine.";
    return { title, lead };
  }

  hello(): void {}
  state(): void {}

  action({ motors }: ArmState, { learned }: Hello): MainAction | null {
    if (motors.length === 0) return null;
    if (learned) return { label: "Move the machine", act: () => this.go("Drive") };
    return { label: "Continue", act: () => this.go("Learn") };
  }
}
