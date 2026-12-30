/** The quiet row "Weigh the parts" of the Model screen, its progress and its result. */

import { button, make, numberField } from "./elements";
import { jointName } from "./helpWords";
import type { LookWatch } from "./lookWatch";
import type { ArmState, Hello, Mechanism } from "./protocol";
import { scaleOf } from "./units";
import { partLine, partNames, segmentLine } from "./weighWords";

/** One entry of a list: what it is about, and what is told. */
const entry = (name: string, words: string) =>
  make("li", {}, make("b", {}, name), make("p", {}, words));

export class WeighView {
  readonly element = make("section", { className: "helps weigh", hidden: true });
  private readonly known = numberField("Known weight, if you have one", 100, "g");
  private readonly start: HTMLButtonElement;
  private readonly progress = make("progress", { max: 1 });
  private readonly doing = make("p", { role: "status" });
  private readonly wait = make("div", { className: "looking", hidden: true }, this.doing, this.progress);
  private readonly offer: HTMLDivElement;
  private readonly segments = make("ul", { className: "given" });
  private readonly segmentBlock = make("div", { hidden: true }, make("h3", {}, "Segments"), this.segments);
  private readonly parts = make("ul", { className: "given" });
  private readonly note = make("p", { className: "dim" });
  private readonly partBlock = make("div", { hidden: true }, make("h3", {}, "Parts"), this.parts, this.note);
  private hello_: Hello | null = null;
  private state_: ArmState | null = null;

  /** `ask` puts the question at the head of the screen. */
  constructor(
    private readonly look: LookWatch,
    ask: () => void,
  ) {
    this.known.input.value = "";
    this.known.input.min = "0";
    this.start = button("Weigh the parts", ask);
    this.offer = make(
      "div",
      {},
      make(
        "p",
        { className: "dim" },
        "The machine holds or lifts each part and reads its motors. A known weight gives grams when the motors report only load.",
      ),
      this.known.field,
      make("div", { className: "row" }, this.start),
    );
    this.element.append(
      make("h2", {}, "Weight of the parts"),
      this.offer,
      this.wait,
      this.segmentBlock,
      this.partBlock,
    );
  }

  /** The known weight that the person typed, or null. */
  get knownGrams(): number | null {
    const value = this.known.input.valueAsNumber;
    return Number.isFinite(value) && value > 0 ? value : null;
  }

  hello(message: Hello): void {
    this.hello_ = message;
    this.showResult(message.model, message.weighing ?? null);
    this.show();
  }

  state(state: ArmState): void {
    this.state_ = state;
    this.show();
  }

  /** Follows the job and shows what belongs to the present moment. */
  show(): void {
    const message = this.hello_;
    if (!message) return;
    const { model, learned } = message;
    const state = this.state_;
    const isWeighing = this.look.isRunning && this.look.target === "weigh";
    const isBusy = !isWeighing && (this.look.isRunning || (state?.learning ?? null) !== null);
    this.element.hidden = !learned || !scaleOf(model) || isBusy;
    // While the head asks, its button is the only one.
    this.offer.hidden = this.look.phase !== "none";
    this.wait.hidden = !isWeighing;
    if (isWeighing) this.showProgress(model, state);
  }

  private showProgress(model: Mechanism | null, state: ArmState | null): void {
    const done = state?.learning ?? 0;
    const job = state?.job?.kind === "weigh_parts" ? state.job : null;
    const what = job?.joint == null ? "the parts" : jointName(model, job.joint);
    this.doing.textContent =
      job?.ask == null ? `The machine weighs ${what}: ${Math.round(done * 100)}%` : "The program waits for you.";
    this.progress.value = done;
    this.progress.ariaLabel = "Weigh the parts";
  }

  private showResult(model: Mechanism | null, weighing: Hello["weighing"] | null): void {
    const segments = weighing?.segments ?? [];
    const parts = weighing?.parts ?? [];
    this.segments.replaceChildren(
      ...segments.map((each) => entry(partNames(model, each.links), segmentLine(each))),
    );
    this.parts.replaceChildren(
      ...parts.map((each) => entry(partNames(model, [each.link]), partLine(each))),
    );
    this.note.textContent = weighing?.note ?? "";
    this.segmentBlock.hidden = segments.length === 0;
    this.partBlock.hidden = parts.length === 0;
  }
}
