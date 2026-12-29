/** The screen on which the machine learns itself. */

import { button, drawer, make } from "../elements";
import { FactList } from "../factList";
import { summary } from "../jointFacts";
import { LearningView } from "../learningView";
import { PluginList } from "../pluginList";
import type { ArmState, Hello, Send } from "../protocol";
import { LOOK_AGAIN, type MainAction, type Panel } from "./panel";

export class LearnPanel implements Panel {
  readonly name = "Learn";
  readonly needsModel = false;
  readonly showsRanges = true;
  readonly hint = "A ring shows how far a joint can turn. The dot shows where it is now.";
  readonly element = make("div");
  private readonly wait = new LearningView();
  private readonly facts = new FactList();
  private readonly help = make(
    "p",
    { className: "help", hidden: true },
    "To help the program with a plain part, ",
    make("a", { href: "/stickers.html", target: "_blank" }, "print stickers"),
    ", put them on and learn again.",
  );
  private readonly again: HTMLElement;
  private hasModel = false;
  private readonly plugins: PluginList[];

  constructor(
    send: Send,
    private readonly go: (screen: string) => void,
  ) {
    this.plugins = [
      new PluginList("tracker", "Follows the points", send),
      new PluginList("explorer", "Chooses the poses", send),
    ];
    this.again = drawer(
      "Advanced",
      make(
        "div",
        { className: "row" },
        button("Learn again", () => send({ type: "learn" })),
        button("Look again, a camera was moved", () => send({ type: "look_again" })),
      ),
      ...this.plugins.map(({ element }) => element),
    );
    this.element.append(this.wait.element, this.facts.element, this.help, this.again);
  }

  head({ learning }: ArmState, { learned, model }: Hello) {
    if (learning !== null) {
      const lead = learned
        ? "The joints are known. The lines on the pictures show them."
        : this.wait.isLong
          ? "This takes longer than usual. The machine still works on it."
          : "This usually takes 5 to 12 minutes. You can watch every motor below the picture.";
      return { title: "The machine learns itself", lead };
    }
    if (learned && model) {
      const took = this.wait.took;
      return {
        title: "The machine knows itself",
        lead: `${summary(model)}${took ? ` The learning took ${took} minutes.` : ""}`,
      };
    }
    return {
      title: "Let the machine learn itself",
      lead: "It moves each motor a little, watches itself and works out how it is built.",
    };
  }

  hello(message: Hello): void {
    const { learned, model } = message;
    this.plugins.forEach((list) => list.hello(message));
    this.hasModel = learned && model !== null;
    this.facts.setModel(this.hasModel ? model : null);
    const isUnsure = model?.joints.some(({ axis }) => axis.status === "unknown") ?? false;
    this.help.hidden = !(learned && isUnsure);
  }

  state({ learning, motors, joints }: ArmState): void {
    this.wait.update(learning, joints.length || motors.length);
    this.facts.element.hidden = !this.hasModel || learning !== null;
    this.facts.update(joints);
    this.again.hidden = learning !== null;
  }

  action({ learning, bumped }: ArmState, { learned }: Hello): MainAction | null {
    if (learning !== null) return null;
    if (bumped.length > 0) return LOOK_AGAIN;
    if (learned) return { label: "Move the machine", act: () => this.go("Drive") };
    return {
      label: "Learn this machine",
      command: { type: "learn" },
      cost: "Every motor moves. This usually takes 5 to 12 minutes.",
    };
  }
}
