/** Plays a planned motion with the ghost arm. */

import type { Preview } from "./protocol";

export class Ghost {
  private poses: number[][] = [];
  private seconds = 0;
  private started = 0;

  /** An empty preview ends the show. */
  play({ poses, seconds }: Pick<Preview, "poses" | "seconds">, now: number): void {
    this.poses = poses;
    this.seconds = seconds;
    this.started = now;
  }

  /** The pose to show at a time in milliseconds. Afterward the last pose stays
   * until the arm rests. */
  at(now: number, armIsBusy: boolean): number[] | null {
    const share = (now - this.started) / 1000 / Math.max(this.seconds, 0.001);
    if (this.poses.length === 0) return null;
    if (share >= 1) {
      if (!armIsBusy && share >= 1.4) this.poses = [];
      return this.poses.at(-1) ?? null;
    }
    const place = Math.max(share, 0) * (this.poses.length - 1);
    const before = this.poses[Math.floor(place)]!;
    const after = this.poses[Math.ceil(place)]!;
    const part = place - Math.floor(place);
    return before.map((from, joint) => from + (after[joint]! - from) * part);
  }
}
