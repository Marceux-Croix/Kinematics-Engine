/** Follows a second look at one joint, the touches of the table or a weighing, from the
 * question to the end. The state report says which job runs, so a reload of the window shows it too. */

import type { ArmState } from "./protocol";

/** How long the program may be silent after the command before the job counts as gone. */
const SILENT_MS = 10_000;

/** The state of the job that the window asked for or found running. */
export class LookWatch {
  /** The joint of the look, the table, the weighing, or null. */
  target: number | "table" | "weigh" | null = null;
  phase: "none" | "asking" | "returning" | "looking" = "none";
  private since = 0;
  /** Whether a state report showed the job. */
  private seen = false;

  /** The joint of the look, or null. */
  get joint(): number | null {
    return typeof this.target === "number" ? this.target : null;
  }

  /** Whether the program works on a look or the table now. */
  get isRunning(): boolean {
    return this.phase === "returning" || this.phase === "looking";
  }

  /** The user wants a job; the question must be confirmed first. */
  ask(target: number | "table" | "weigh"): void {
    if (this.isRunning) return;
    this.target = target;
    this.phase = "asking";
  }

  /** The command was sent. */
  start(now: number): void {
    this.phase = "returning";
    this.since = now;
    this.seen = false;
  }

  /** Ends the watch: the user said no, the program refused, or the job is over. */
  end(): void {
    this.phase = "none";
    this.target = null;
    this.seen = false;
  }

  /** Takes a new state report. */
  see({ job, learning, busy, mode }: ArmState, now: number): void {
    if (job && job.kind !== "learning") {
      const of = { look_at_joint: null, touch_table: "table", weigh_parts: "weigh" } as const;
      this.target = job.kind === "look_at_joint" ? job.joint : of[job.kind];
      // Before the second look begins, the machine goes back to its first position.
      this.phase = learning === null ? "returning" : "looking";
      this.seen = true;
      return;
    }
    if (!this.isRunning) return;
    if (this.seen || mode === "stopped" || mode === "locked") this.end();
    else if (busy) this.since = now;
    else if (now - this.since > SILENT_MS) this.end();
  }
}
