/** The screen that shows what was learned, and takes the few facts that no camera
 * can see. */

import { button, degrees, drawer, make, numberField, radians } from "../elements";
import { PluginList } from "../pluginList";
import type { ArmState, Hello, Send, Triple } from "../protocol";
import type { MainAction, Panel } from "./panel";

export class ModelPanel implements Panel {
  readonly name = "Model";
  readonly hint = "The gray plane is the lowest place that the arm has reached.";
  readonly element = make("div");
  private readonly size = make("div");
  private readonly rows = make("tbody");
  private readonly gripper = make("div");
  private readonly boxes = make("div");
  private readonly exporters: PluginList;
  private readonly save = button("Save with the plugin", () => location.assign("/api/export"));
  private message: Hello | null = null;
  private tip: Triple | null = null;
  private setLength: (() => void) | null = null;

  constructor(private readonly send: Send) {
    this.exporters = new PluginList("exporter", "Writes the model to a file", send);
    const head = ["Joint", "From", "To", "Axis"].map((title) => make("th", {}, title));
    this.element.append(
      this.size,
      make("table", {}, make("thead", {}, make("tr", {}, ...head)), this.rows),
      drawer("Gripper", this.gripper),
      drawer("Boxes to stay away from", this.boxes),
      drawer("Other file types", this.exporters.element, this.save),
    );
  }

  hello(message: Hello): void {
    this.message = message;
    this.exporters.hello(message);
    const ready = message.plugins.some(({ kind, active }) => kind === "exporter" && active);
    this.save.disabled = !ready || !message.model;
    this.showSize(message);
    this.showJoints(message);
    this.showGripper(message);
    this.showBoxes(message);
  }

  state({ tip }: ArmState): void {
    this.tip = tip;
  }

  action(_: ArmState, { model, learned }: Hello): MainAction | null {
    if (!learned) return null;
    if (model?.millimeters_per_unit) {
      return {
        label: "Save as robot file (URDF)",
        act: () => location.assign("/api/model.urdf"),
      };
    }
    return this.setLength && { label: "Set the size", act: this.setLength };
  }

  private showSize({ measurable, model, learned }: Hello): void {
    this.setLength = null;
    const scale = model?.millimeters_per_unit?.value;
    const longest = [...measurable].sort((a, b) => b.distance - a.distance)[0];
    if (!learned || !longest) {
      this.size.replaceChildren(make("p", {}, "Learn the arm first."));
      return;
    }
    const [a, b] = longest.joints.map((joint) => model!.joints[joint]!.name);
    const { field, input } = numberField(
      `Distance from the center of ${a} to the center of ${b}`,
      scale ? Math.round(longest.distance * scale * 10) / 10 : 100,
      "mm",
    );
    const set = () => {
      const millimeters = input.valueAsNumber;
      this.send({ type: "set_length", joints: longest.joints, millimeters });
    };
    input.addEventListener("change", () => scale && set());
    this.setLength = set;
    const why = "A camera cannot see how large the arm is. Measure this one distance on the arm.";
    this.size.replaceChildren(make("p", {}, why), field);
  }

  private showJoints({ model }: Hello): void {
    this.rows.replaceChildren(
      ...(model?.joints ?? []).map(({ name, range, axis }) => {
        const end = (value: number) => make("td", {}, `${degrees(value).toFixed(0)}\u00b0`);
        const sure =
          axis.status === "unknown"
            ? "not known"
            : `\u00b1${degrees(axis.deviation ?? 0).toFixed(1)}\u00b0`;
        const row = make("tr", {}, make("td", {}, name), ...range.value.map(end), make("td", {}, sure));
        const reasons = [axis.reason, range.reason].filter(Boolean);
        if (reasons.length === 0) return row;
        row.title = reasons.join(" ");
        row.classList.add("unsure");
        return row;
      }),
    );
  }

  private showGripper({ model }: Hello): void {
    const joints = model?.joints ?? [];
    const now = model?.gripper;
    const choice = make(
      "select",
      {},
      make("option", { value: "" }, "No gripper"),
      ...joints.map(({ name }, index) => make("option", { value: String(index) }, name)),
    );
    choice.value = now ? String(now.joint) : "";
    const range = joints[now?.joint ?? joints.length - 1]?.range.value ?? [0, 0];
    const open = numberField("Open at", Math.round(degrees(now?.open ?? range[1])), "\u00b0");
    const closed = numberField("Closed at", Math.round(degrees(now?.closed ?? range[0])), "\u00b0");
    const set = () => {
      this.send({
        type: "set_gripper",
        joint: choice.value === "" ? null : Number(choice.value),
        open: radians(open.input.valueAsNumber),
        closed: radians(closed.input.valueAsNumber),
      });
    };
    const label = make("label", { className: "field" }, "Joint that opens it", choice);
    this.gripper.replaceChildren(label, open.field, closed.field, button("Set gripper", set));
  }

  private showBoxes({ boxes, model }: Hello): void {
    const scale = model?.millimeters_per_unit?.value;
    const unit = scale ? "mm" : "units";
    const sizes = ["Width", "Depth", "Height"].map((name) =>
      numberField(name, scale ? 80 : 0.1, unit),
    );
    const add = () => {
      if (!this.tip || !this.message) return;
      const half = sizes.map(({ input }) => input.valueAsNumber / (scale ?? 1) / 2);
      const corner = (sign: number) => this.tip!.map((at, i) => at + sign * half[i]!) as Triple;
      this.send({ type: "set_boxes", boxes: [...this.message.boxes, [corner(-1), corner(1)]] });
    };
    const list = boxes.map((_, index) => {
      const kept = boxes.filter((_, other) => other !== index);
      const remove = button("Remove", () => this.send({ type: "set_boxes", boxes: kept }));
      return make("li", {}, `Box ${index + 1} `, remove);
    });
    const how = "Bring the tip to the middle of the box, add the box, then move away.";
    this.boxes.replaceChildren(
      make("p", {}, how),
      ...sizes.map(({ field }) => field),
      button("Add a box around the tip", add),
      make("ul", {}, ...list),
    );
  }
}
