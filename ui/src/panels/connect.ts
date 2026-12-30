/** The first screen: what was found, and how to place the cameras. */

import { make } from "../elements";
import type { ArmState, Hello } from "../protocol";
import type { MainAction, Panel } from "./panel";

/** Writes a count with its noun, for example "No cameras" or "1 motor". */
const count = (number: number, one: string) => `${number || "No"} ${one}${number === 1 ? "" : "s"}`;

/** The Connect screen. */
export class ConnectPanel implements Panel {
  readonly name = "Connect";
  readonly needsModel = false;
  readonly showsRanges = true;
  readonly hint = "Turn the view with the mouse.";
  readonly element = make("div");

  /** `go` opens another screen. */
  constructor(private readonly go: (screen: string) => void) {
    const checks: [string, string][] = [
      // These camera places gave the best learning results with simulated arms
      // (docs/trials/scene-trial-findings.md).
      [
        "Place the cameras",
        "Put them at most two machine lengths away and a little higher than the machine. Each picture must show the whole machine, also when it stretches out.",
      ],
      ["Keep the cameras still", "After a camera moves, the program must find its new position."],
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

  /** Returns the title and text of the screen. */
  head({ motors }: ArmState, { cameras, learned }: Hello) {
    const title = `${count(motors.length, "motor")} and ${count(cameras.length, "camera").toLowerCase()} found`;
    if (motors.length === 0) {
      return { title, lead: "Connect the machine and its power, then start the workbench program again." };
    }
    const lead = learned
      ? "The machine is learned and ready to move."
      : "The program learns the shape of the machine next. You do not describe the machine.";
    return { title, lead };
  }

  hello(): void {}
  state(): void {}

  /** Returns the main button, or null when no motor was found. */
  action({ motors }: ArmState, { learned }: Hello): MainAction | null {
    if (motors.length === 0) return null;
    if (learned) return { label: "Move the machine", act: () => this.go("Drive") };
    return { label: "Continue", act: () => this.go("Learn") };
  }
}
