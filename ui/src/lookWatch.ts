/** Follows a second look at one joint, from the question to its end. The program reports only
 * a progress, so the window keeps which joint it asked for. */

import type { ArmState } from "./protocol";

/** How long the way back to the first position may be silent before the look counts as gone. */
const SILENT_MS = 10_000;

/** The state of the second look. */
export class LookWatch {
  /** The joint of the look, or null. */
  joint: number | null = null;
  phase: "none" | "asking" | "returning" | "looking" = "none";
  private since = 0;

  /** Whether the program works on a look now. */
  get isRunning(): boolean {
    return this.phase === "returning" || this.phase === "looking";
  }

  /** The user wants a look; the area must be confirmed first. */
  ask(joint: number): void {
    if (this.isRunning) return;
    this.joint = joint;
    this.phase = "asking";
  }

  /** The command was sent. */
  start(now: number): void {
    this.phase = "returning";
    this.since = now;
  }

  /** Ends the watch: the user said no, the program refused, or the look is over. */
  end(): void {
    this.phase = "none";
    this.joint = null;
  }

  /** Takes a new state report. */
  see({ learning, busy, mode }: ArmState, now: number): void {
    if (this.phase === "looking" && learning === null) this.end();
    if (this.phase !== "returning") return;
    if (learning !== null) this.phase = "looking";
    else if (mode === "stopped" || mode === "locked") this.end();
    else if (busy) this.since = now;
    else if (now - this.since > SILENT_MS) this.end();
  }
}
