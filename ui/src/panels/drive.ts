/** The screen on which the user moves the arm. */

import { button, drawer, make } from "../elements";
import { heldButton } from "../held";
import { JointList } from "../jointList";
import type { ArmState, Hello, Send, Triple } from "../protocol";
import type { MainAction, Panel } from "./panel";

const DIRECTIONS: [string, Triple][] = [
  ["Left", [0, 1, 0]],
  ["Right", [0, -1, 0]],
  ["Forward", [1, 0, 0]],
  ["Back", [-1, 0, 0]],
  ["Up", [0, 0, 1]],
  ["Down", [0, 0, -1]],
];

export class DrivePanel implements Panel {
  readonly name = "Drive";
  readonly hint =
    "Drag the blue ball to move the tip. Drag a part of the arm to turn its joint.";
  readonly element = make("div");
  private readonly gripper = make("div", { className: "row", hidden: true });
  private readonly turns = make("div", { className: "turns" });
  private readonly list = make("ol", { className: "joints" });
  private readonly joints: JointList;

  constructor(private readonly send: Send) {
    const letGo = () => send({ type: "end_jog" });
    const pad = make("div", { className: "pad" });
    for (const [label, direction] of DIRECTIONS) {
      pad.append(heldButton(label, () => send({ type: "jog_tip", direction }), letGo));
    }
    this.joints = new JointList(this.list, (joint, position) => {
      send({ type: "set_joint", joint, position });
    });
    this.gripper.append(
      button("Open gripper", () => send({ type: "gripper", open: true })),
      button("Close gripper", () => send({ type: "gripper", open: false })),
    );
    this.element.append(
      make("p", {}, "Drag the blue ball, or click a place in a picture. The ghost arm shows the way first."),
      this.gripper,
      drawer("Move with buttons", make("h3", {}, "Tip, while held"), pad, make("h3", {}, "Joints, while held"), this.turns),
      drawer("Joint angles", this.list),
    );
  }

  hold(joint: number | null): void {
    this.joints.hold(joint);
  }

  hello({ model }: Hello): void {
    this.gripper.hidden = !model?.gripper;
    this.joints.setModel(model);
    const letGo = () => this.send({ type: "end_jog" });
    this.turns.replaceChildren(
      ...(model?.joints ?? []).flatMap(({ name }, joint) => {
        const turn = (label: string, speed: number) => {
          const jog = () => this.send({ type: "jog_joint", joint, speed });
          const held = heldButton(label, jog, letGo);
          held.setAttribute("aria-label", `${name} ${speed < 0 ? "down" : "up"}`);
          return held;
        };
        return [turn("\u2212", -1), make("span", {}, name), turn("+", 1)];
      }),
    );
  }

  state({ joints, goals }: ArmState): void {
    this.joints.update(joints, goals);
  }

  action({ bumped }: ArmState): MainAction | null {
    return bumped.length > 0 ? { label: "Look again", command: { type: "look_again" } } : null;
  }
}
