/** The screen on which the machine learns itself. */

import { button, drawer, make } from "../elements";
import { FactList } from "../factList";
import { summary } from "../jointFacts";
import { watchTitle } from "../helpWords";
import { LearningView } from "../learningView";
import type { LookWatch } from "../lookWatch";
import { PluginList } from "../pluginList";
import type { ArmState, Hello, Send } from "../protocol";
import { STANDS_THERE } from "../startCheck";
import { LOOK_AGAIN, type MainAction, type Panel } from "./panel";

/** The Learn screen. */
export class LearnPanel implements Panel {
  readonly name = "Learn";
  readonly needsModel = false;
  readonly showsRanges = true;
  readonly hint = "A ring shows how far a joint can turn. The dot shows where it is now.";
  readonly element = make("div");
  private readonly wait = new LearningView();
  private readonly facts = new FactList();
  /** The hint to print stickers, shown when a joint stayed unknown. */
  private readonly help = make(
    "p",
    { className: "help", hidden: true },
    "To help the program with a plain part, ",
    make("a", { href: "/stickers.html", target: "_blank" }, "print stickers"),
    ", put them on and learn again.",
  );
  /** The way to the other helps, which are on the Model screen. */
  private readonly ways = make("p", { className: "help", hidden: true });
  private readonly again: HTMLElement;
  /** For when the pictures do not show the start position. */
  private readonly stands: HTMLButtonElement;
  /** Whether the program learned a model by itself. */
  private hasModel = false;
  private readonly plugins: PluginList[];

  /** `send` passes a command to the program; `go` opens another screen; `look` follows a
   * second look or the touches of the table, which are not a learning run. */
  constructor(
    send: Send,
    private readonly go: (screen: string) => void,
    private readonly look: LookWatch,
  ) {
    this.plugins = [
      new PluginList("tracker", "Follows the points", send),
      new PluginList("explorer", "Chooses the poses", send),
    ];
    this.stands = button("The machine stands in its start position", () => send(STANDS_THERE));
    this.stands.hidden = true;
    this.again = drawer(
      "Advanced",
      make(
        "div",
        { className: "row" },
        button("Learn again", () => send({ type: "learn" })),
        button("Look again, a camera was moved", () => send({ type: "look_again" })),
        this.stands,
      ),
      ...this.plugins.map(({ element }) => element),
    );
    this.element.append(this.wait.element, this.facts.element, this.ways, this.help, this.again);
    this.ways.append(button("See ways to help with the other joints", () => go("Model")));
  }

  /** Returns the title and text, for before, during and after the learning. */
  head({ learning }: ArmState, { learned, model }: Hello) {
    if (this.look.isRunning) {
      const title = watchTitle(this.look.target!, model);
      return { title, lead: "The machine moves. Stay near the Stop button." };
    }
    if (learning !== null) {
      const lead = learned
        ? "The joints are learned. Blue lines show them on the camera pictures."
        : this.wait.isLong
          ? "Learning takes longer than usual. It is still running."
          : "An arm usually takes 10 to 30 minutes. The positions of all motors are below the picture.";
      return { title: "Learning", lead };
    }
    if (learned && model) {
      const took = this.wait.took;
      return {
        title: "Learning is complete",
        lead: `${summary(model)}${took ? ` The learning took ${took} minutes.` : ""}`,
      };
    }
    return {
      title: "Learn the machine",
      lead: "The program moves each motor a little, watches through the cameras and calculates the shape of the machine.",
    };
  }

  /** Shows the learned joints and the plugins of the newest message. */
  hello(message: Hello): void {
    const { learned, model } = message;
    this.plugins.forEach((list) => list.hello(message));
    this.hasModel = learned && model !== null;
    this.facts.setModel(this.hasModel ? model : null);
    const isUnsure = model?.joints.some(({ axis }) => axis.status === "unknown") ?? false;
    this.help.hidden = !(learned && isUnsure);
    this.ways.hidden = !(learned && isUnsure && message.helps.available);
  }

  /** Shows the progress of the learning and the positions of the joints. */
  state({ job, learning, motors, joints, start_check }: ArmState): void {
    // The other jobs show their progress on the Model screen, and must not count as learning time.
    if ((job?.kind ?? "learning") === "learning") this.wait.update(learning, joints.length || motors.length);
    this.facts.element.hidden = !this.hasModel || learning !== null;
    this.facts.update(joints);
    this.again.hidden = learning !== null;
    this.stands.hidden = !start_check?.can_look || start_check.looks;
  }

  /** Returns the main button: none while it learns. */
  action({ learning, bumped }: ArmState, { learned }: Hello): MainAction | null {
    if (learning !== null) return null;
    if (bumped.length > 0) return LOOK_AGAIN;
    if (learned) return { label: "Move the machine", act: () => this.go("Drive") };
    return {
      label: "Learn this machine",
      command: { type: "learn" },
      cost: "Every motor moves. An arm usually takes 10 to 30 minutes.",
    };
  }
}
