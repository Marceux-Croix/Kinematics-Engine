/** Measures how long the learning takes. The program does not send its start, so a
 * window that was opened in the middle does not know the time and does not guess. */

export class LearningClock {
  private wasLearning: boolean | null = null;
  private started: number | null = null;
  private ended: number | null = null;

  update(isLearning: boolean, now: number): void {
    if (isLearning && this.wasLearning === false) {
      this.started = now;
      this.ended = null;
    }
    if (!isLearning && this.wasLearning) this.ended = now;
    this.wasLearning = isLearning;
  }

  /** Milliseconds, or null when the start was not seen. */
  elapsed(now: number): number | null {
    return this.started === null ? null : (this.ended ?? now) - this.started;
  }
}

export function minutes(milliseconds: number): string {
  const seconds = Math.floor(milliseconds / 1000);
  return `${Math.floor(seconds / 60)}:${String(seconds % 60).padStart(2, "0")}`;
}
