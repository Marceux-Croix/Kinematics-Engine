/** Chooses what the 3D view shows: the model, or the draft of a learning run. */

import type { Mechanism } from "./protocol";

export interface Shown {
  model: Mechanism | null;
  isDraft: boolean;
  /** Whether the view turns to the machine again. A draft that follows a draft does not. */
  reframe: boolean;
}

export class ShownModel {
  private learned: Mechanism | null = null;
  private drafted: Mechanism | null = null;

  /** Returns what to show now, or null when nothing changes. */
  setLearned(model: Mechanism | null): Shown | null {
    if (JSON.stringify(model) === JSON.stringify(this.learned)) return null;
    this.learned = model;
    return this.drafted ? null : { model, isDraft: false, reframe: false };
  }

  setDraft(model: Mechanism | null): Shown | null {
    const last = this.drafted;
    this.drafted = model;
    if (model) return { model, isDraft: true, reframe: !last };
    return last ? { model: this.learned, isDraft: false, reframe: true } : null;
  }
}
