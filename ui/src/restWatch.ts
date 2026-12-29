/** Tells whether the machine rests. After a drag of a joint the program says "busy"
 * until the next command, also when the joint arrived long ago. Without a goal and
 * without a running plan, the machine rests after a moment. */

import type { ArmState } from "./protocol";

const MOMENT_MS = 1500;

export class RestWatch {
  private since: number | null = null;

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
