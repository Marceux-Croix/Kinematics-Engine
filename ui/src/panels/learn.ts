/** The screen on which the arm learns itself. */

import { button, drawer, make } from "../elements";
import { PluginList } from "../pluginList";
import type { ArmState, Hello, Send } from "../protocol";
import type { MainAction, Panel } from "./panel";

export class LearnPanel implements Panel {
  readonly name = "Learn";
  readonly hint = "The blue lines in the pictures are what the program knows of the arm.";
  readonly element = make("div");
  private readonly words = make("p");
  private readonly bar = make("progress", { max: 1, hidden: true });
  private readonly doubts = make("ul");
  private learned = false;
  private readonly plugins: PluginList[];

  constructor(
    send: Send,
    private readonly go: (screen: string) => void,
  ) {
    this.plugins = [
      new PluginList("tracker", "Follows the points", send),
      new PluginList("explorer", "Chooses the poses", send),
    ];
    this.element.append(
      this.bar,
      this.words,
      this.doubts,
      drawer(
        "Advanced",
        button("Learn again", () => send({ type: "learn" })),
        button("Look again, a camera was moved", () => send({ type: "look_again" })),
        ...this.plugins.map(({ element }) => element),
      ),
    );
  }

  hello(message: Hello): void {
    const { learned, model } = message;
    this.plugins.forEach((list) => list.hello(message));
    this.learned = learned;
    const unsure = learned ? (model?.joints ?? []) : [];
    const unknown = unsure.filter(({ axis }) => axis.status === "unknown");
    const lines = unknown.map(({ name, axis }) =>
      make("li", {}, `${name}: not known. ${axis.reason ?? ""}`),
    );
    const sheet = make("a", { href: "/stickers.html", target: "_blank" }, "Print stickers");
    this.doubts.replaceChildren(...lines, ...(lines.length > 0 ? [make("li", {}, sheet)] : []));
  }

  state({ learning }: ArmState): void {
    this.bar.hidden = learning === null;
    if (learning !== null) this.bar.value = learning;
    const words =
      learning !== null
        ? learning < 0.65
          ? "The arm makes small moves and watches itself. This takes about three minutes."
          : "The joints are known. Now the arm feels for the end of each joint, with little force."
        : this.learned
          ? "The arm knows itself."
          : "The arm moves each joint a little, watches itself and works out how it is built.";
    if (this.words.textContent !== words) this.words.textContent = words;
  }

  action({ learning, bumped }: ArmState, { learned }: Hello): MainAction | null {
    if (learning !== null) return null;
    if (bumped.length > 0) return { label: "Look again", command: { type: "look_again" } };
    if (learned) return { label: "Drive the arm", act: () => this.go("Drive") };
    return { label: "Learn this arm", command: { type: "learn" } };
  }
}
