/** The screen that shows what was learned, and takes the few facts that no camera
 * can see. */

import { BoxForm } from "../boxForm";
import { button, drawer, make } from "../elements";
import { FactList } from "../factList";
import { GripForm } from "../gripForm";
import { HelpsView, type HelpsHooks } from "../helpsView";
import { jointName, watchTitle } from "../helpWords";
import type { LookWatch } from "../lookWatch";
import { summary } from "../jointFacts";
import { motorNotes } from "../motorNotes";
import { PluginList } from "../pluginList";
import type { ArmState, Command, Hello, Send } from "../protocol";
import { SizeForm } from "../sizeForm";
import { scaleOf } from "../units";
import { SAFETY_CHECK, TABLE_CHECK } from "../words";
import type { MainAction, Panel } from "./panel";

/** The Model screen. */
export class ModelPanel implements Panel {
  readonly name = "Model";
  readonly needsModel = true;
  readonly showsRanges = true;
  readonly hint = "A ring shows how far a joint can turn. The dot shows where it is now.";
  readonly element = make("div");
  private readonly size: SizeForm;
  private readonly facts = new FactList();
  /** The notes about motors that the model does not explain. */
  private readonly motors = make("p", { className: "reason" });
  private readonly grip: GripForm;
  private readonly boxes: BoxForm;
  private readonly exporters: PluginList;
  private readonly save = button("Save with the plugin", () => location.assign("/api/export"));
  private readonly mujoco = button("Save the model (MJCF, for MuJoCo)", () =>
    location.assign("/api/model.mjcf"),
  );

  private readonly helps: HelpsView;

  /** `send` passes a command to the program; `look` follows a second look or the table. */
  constructor(
    send: Send,
    private readonly look: LookWatch,
    private readonly hooks: HelpsHooks,
  ) {
    this.helps = new HelpsView(send, look, this.facts, hooks);
    this.size = new SizeForm(send);
    this.grip = new GripForm(send);
    this.boxes = new BoxForm(send);
    this.exporters = new PluginList("exporter", "Writes the model to a file", send);
    this.element.append(
      this.size.element,
      this.helps.first,
      this.helps.element,
      make("div", { className: "block" }, this.facts.element, this.motors),
      drawer("Grip", this.grip.element),
      drawer("Boxes to stay away from", this.boxes.element),
      drawer(
        "Other file types",
        make("div", { className: "row" }, this.mujoco),
        this.exporters.element,
        make("div", { className: "row" }, this.save),
      ),
    );
  }

  /** Returns the title and text, which asks for a measurement when no size is set. */
  head(_: ArmState, { model }: Hello) {
    if (this.look.isRunning) {
      const title = watchTitle(this.look.target!, model);
      return { title, lead: "The machine moves. Stay near the Stop button." };
    }
    const known = model ? summary(model) : "";
    const lead = scaleOf(model)
      ? known
      : `${known} The cameras do not show the real size. Measure one distance on the machine and enter it below.`;
    return { title: "Learned model", lead };
  }

  /** Shows the newest model, and allows saving when there is one. */
  hello(message: Hello): void {
    const { model, plugins } = message;
    this.exporters.hello(message);
    const isReady = plugins.some(({ kind, active }) => kind === "exporter" && active);
    this.save.disabled = !isReady || !model;
    this.mujoco.disabled = !model;
    this.size.hello(message);
    // With the helps, their length form is the only one.
    if (message.helps.available) this.size.element.hidden = true;
    this.facts.setModel(model);
    this.motors.textContent = motorNotes(model);
    this.grip.hello(message);
    this.boxes.hello(message);
    this.helps.hello(message);
  }

  /** Keeps the tip place for new boxes and moves the dials. */
  state(state: ArmState): void {
    this.boxes.tip = state.tip;
    this.facts.update(state.joints);
    this.look.see(state, performance.now());
    this.helps.state(state);
  }

  /** The program did not accept the last command. */
  refused(): void {
    // A look that already runs does not end because another command was refused.
    if (this.look.phase === "looking") return;
    this.look.end();
    this.helps.show();
  }

  /** The joints that the 3D view marks. */
  marks(): number[] {
    return this.helps.marks();
  }

  /** Offers to set the size, or to save the model once it has one. Null before the machine
   * learned. */
  action(_: ArmState, { model, learned, helps }: Hello): MainAction | null {
    if (!learned || this.look.isRunning) return null;
    const { target } = this.look;
    if (target === "table") return this.askTable();
    if (target !== null) return this.askLook(target, jointName(model, target));
    if (scaleOf(model)) {
      // Only the MuJoCo format can hold a closed loop.
      const [name, file] = model?.loops?.length ? ["MJCF", "mjcf"] : ["URDF", "urdf"];
      return { label: `Save the model (${name})`, act: () => location.assign(`/api/model.${file}`) };
    }
    const set = helps.available ? () => this.helps.length.submit() : this.size.set;
    return set && { label: "Set the size", act: set };
  }

  /** The question before the machine moves for a second look. */
  private askLook(joint: number, name: string): MainAction {
    return this.question(
      "Move and look",
      `The machine moves to look at ${name}. ${SAFETY_CHECK}`,
      { type: "look_at_joint", joint },
    );
  }

  /** The question before the machine moves down to the table. */
  private askTable(): MainAction {
    return this.question(
      "Move and touch",
      `The machine moves down to touch the table. ${TABLE_CHECK}`,
      { type: "touch_table", only_the_table_is_near: true },
    );
  }

  private question(label: string, ask: string, command: Command): MainAction {
    const answer = (act: () => void) => () => {
      act();
      this.helps.show();
      this.hooks.redraw();
    };
    return {
      label,
      ask,
      command,
      act: answer(() => this.look.start(performance.now())),
      cancel: answer(() => this.look.end()),
    };
  }
}
