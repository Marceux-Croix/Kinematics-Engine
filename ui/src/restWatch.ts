/** Tells whether the machine rests. After a drag of a joint the program says "busy"
 * until the next command, also when the joint arrived long ago. Without a goal and
 * without a running plan, the machine rests after a moment. */

import type { ArmState } from "./protocol";

/** How long a machine without a goal and a plan still counts as busy, in milliseconds. */
const MOMENT_MS = 1500;

/** Decides whether the machine is busy, better than the report alone. */
export class RestWatch {
  /** When the machine became idle while still reported busy, in milliseconds. */
  private since: number | null = null;

  /** Returns whether the machine counts as busy at time `now` in milliseconds. */
  isBusy({ busy, running, goals }: ArmState, now: number): boolean {
    const isIdle = running === null && goals.every((goal) => goal === null);
    if (!busy || !isIdle) {
      this.since = null;
      return busy;
    }
    this.since ??= now;
    return now - this.since < MOMENT_MS;
  }
}
