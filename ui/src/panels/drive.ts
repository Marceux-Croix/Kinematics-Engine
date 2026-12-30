/** The screen on which the user moves the machine. */

import { ChannelList } from "../channelList";
import { button, drawer, make } from "../elements";
import { JointList } from "../jointList";
import type { ArmState, Hello, Send } from "../protocol";
import { tipPad } from "../tipPad";
import type { TipChoice } from "../tipChoice";
import { directions, upOf } from "../upright";
import { LOOK_AGAIN, type MainAction, type Panel } from "./panel";

/** The Drive screen. */
export class DrivePanel implements Panel {
  readonly name = "Drive";
  readonly needsModel = true;
  readonly showsRanges = false;
  readonly hint = "Drag the ball to move the tip. Drag a part to move its joint.";
  readonly element = make("div");
  private readonly grip = make("div", { className: "block", hidden: true });
  private readonly joints: JointList;
  private readonly channels: ChannelList;
  private readonly others: HTMLDetailsElement;
  /** The vector of each named direction, for the buttons that move the tip. */
  private ways = directions(upOf(null));

  /** Number of tips in the last state report. */
  private tipCount = 0;

  /** `send` passes a command to the program; `choice` is the tip that the buttons move. */
  constructor(send: Send, choice: TipChoice) {
    const letGo = () => send({ type: "end_jog" });
    this.joints = new JointList({
      slide: (joint, position) => send({ type: "set_joint", joint, position }),
      jog: (joint, speed) => send({ type: "jog_joint", joint, speed }),
      letGo,
    });
    this.channels = new ChannelList(send);
    this.others = drawer("Other outputs and inputs", this.channels.element);
    this.grip.append(
      make("h2", {}, "Grip"),
      make(
        "div",
        { className: "row" },
        button("Open", () => send({ type: "gripper", open: true })),
        button("Close", () => send({ type: "gripper", open: false })),
      ),
    );
    // Closed until asked for: the balls are the main way to move the machine.
    // The element stays, so it remembers whether the user opened it.
    this.element.append(
      drawer(
        "Buttons and sliders",
        this.grip,
        make(
          "div",
          { className: "block" },
          make("h2", {}, "Tip, while held"),
          tipPad(
            (direction) =>
              send({ type: "jog_tip", direction: this.ways[direction], tip: choice.named(this.tipCount) }),
            letGo,
          ),
        ),
        make("h2", {}, "Joints"),
        this.joints.element,
      ),
      this.others,
    );
  }

  /** Returns the title and text of the screen. */
  head() {
    return {
      title: "Move the machine",
      lead: "Drag a ball, or click a place in a picture. A transparent copy shows the move first.",
    };
  }

  /** Marks the row of the joint that is dragged in the 3D view. */
  hold(joint: number | null): void {
    this.joints.hold(joint);
  }

  hello(message: Hello): void {
    const { model, outputs, inputs } = message;
    this.others.hidden = outputs.length + inputs.length === 0;
    this.channels.hello(message);
    this.grip.hidden = !model?.gripper;
    this.joints.setModel(model);
    this.ways = directions(upOf(model));
  }

  state({ joints, goals, tips, outputs, readings }: ArmState): void {
    this.tipCount = tips.length;
    this.joints.update(joints, goals);
    this.channels.update(outputs, readings);
  }

  /** Offers "Look again" after a camera was moved, else nothing. */
  action({ bumped }: ArmState): MainAction | null {
    return bumped.length > 0 ? LOOK_AGAIN : null;
  }
}
