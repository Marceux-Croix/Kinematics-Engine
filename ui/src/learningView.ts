/** Shows the wait: the share that is done, the time, and the three parts of the work. */

import { make } from "./elements";
import { LearningClock, minutes } from "./learningClock";
import { learningParts } from "./learningParts";
import { write } from "./lead";

/** The longest time that the learning usually takes: 30 minutes. */
const USUAL_MS = 30 * 60_000;

/** The block on the Learn screen that shows the progress. */
export class LearningView {
  readonly element = make("section", { className: "wait", hidden: true });
  private readonly share = make("span", { className: "share" });
  private readonly time = make("span", { className: "clock" });
  private readonly clock = new LearningClock();
  /** One row for each of the three parts. */
  private readonly rows = learningParts(0, 0).map(({ title }) => {
    const words = make("span");
    const bar = make("progress", { max: 1, ariaLabel: title });
    const text = make("div", {}, make("b", {}, title), make("br"), words, bar);
    return { item: make("li", {}, make("span", { className: "mark" }), text), words, bar };
  });

  constructor() {
    this.element.append(
      make("div", { className: "figure" }, this.share, this.time),
      make("ol", { className: "parts" }, ...this.rows.map(({ item }) => item)),
      make(
        "p",
        { className: "calm" },
        "Stay near the Stop button. The machine sometimes stands still while the program calculates.",
      ),
    );
  }

  /** Shows the share that is done (0 to 1), or hides the block when the machine does not learn. */
  update(learning: number | null, joints: number): void {
    const now = performance.now();
    this.clock.update(learning !== null, now);
    this.element.hidden = learning === null;
    if (learning === null) return;
    write(this.share, `${Math.round(learning * 100)}%`);
    const elapsed = this.clock.elapsed(now);
    write(this.time, elapsed === null ? "" : `${minutes(elapsed)} so far`);
    learningParts(learning, joints).forEach(({ words, state, done }, index) => {
      const row = this.rows[index]!;
      row.item.dataset.state = state;
      write(row.words, words);
      row.bar.value = done;
    });
  }

  /** Whether this takes longer than the user was told. */
  get isLong(): boolean {
    return (this.clock.elapsed(performance.now()) ?? 0) > USUAL_MS;
  }

  /** For example "9:40", or null when the window did not see the start. */
  get took(): string | null {
    const elapsed = this.clock.elapsed(performance.now());
    return elapsed === null ? null : minutes(elapsed);
  }
}
