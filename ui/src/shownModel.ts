/** Chooses what the 3D view shows: the model, or the draft of a learning run. */

import type { Mechanism } from "./protocol";

/** What the 3D view must show now. */
export interface Shown {
  /** The model to draw, or null to draw no machine. */
  model: Mechanism | null;
  /** Whether `model` is a draft: what the program understands while it still learns. */
  isDraft: boolean;
  /** Whether the view turns to the machine again. A draft that follows a draft does not. */
  reframe: boolean;
}

/** Keeps the learned model and the draft apart. A draft, while there is one, hides the model. */
export class ShownModel {
  private learned: Mechanism | null = null;
  private drafted: Mechanism | null = null;

  /** Takes the learned model. Returns what to show now, or null when the view stays as it is
   * (the same model again, or a draft is on show). */
  setLearned(model: Mechanism | null): Shown | null {
    if (JSON.stringify(model) === JSON.stringify(this.learned)) return null;
    this.learned = model;
    return this.drafted ? null : { model, isDraft: false, reframe: false };
  }

  /** Takes a draft, or null to end it. Returns what to show now, or null when the view stays as
   * it is. */
  setDraft(model: Mechanism | null): Shown | null {
    const last = this.drafted;
    this.drafted = model;
    if (model) return { model, isDraft: true, reframe: !last };
    return last ? { model: this.learned, isDraft: false, reframe: true } : null;
  }
}
