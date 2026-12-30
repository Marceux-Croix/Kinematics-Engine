/** Plays a planned motion with the ghost arm: the pale copy of the machine that shows a move. */

import type { Preview } from "./protocol";

/** Gives the pose of the ghost arm at each moment of a planned motion. */
export class Ghost {
  private poses: number[][] = [];
  private seconds = 0;
  private started = 0;

  /** Starts a motion. `poses` are joint positions evenly spread over `seconds`; `now` is in
   * milliseconds. An empty list ends the motion. */
  play({ poses, seconds }: Pick<Preview, "poses" | "seconds">, now: number): void {
    this.poses = poses;
    this.seconds = seconds;
    this.started = now;
  }

  /** Returns the joint positions to show at time `now` in milliseconds, or null when no motion
   * plays. After the end, the last pose stays until the arm is not busy and the motion time plus
   * 40 percent has passed. */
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
