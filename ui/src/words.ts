/** Says what the machine is doing, and what must come first. */

import type { ArmState, Command } from "./protocol";

/** What the user must check before the machine may move. */
export const SAFETY_CHECK =
  "Check that nobody is near the machine and that you can reach its power switch.";
/** What the user must check before the machine may touch the table. */
export const TABLE_CHECK =
  "Check that only the table is near the machine, that nobody is near it, and that you can reach its power switch.";
/** What the window says when the connection to the program is lost. */
export const NO_CONNECTION =
  "The window has no connection to the program, so its Stop button does not work. Use the power switch to stop the machine. Start the workbench program again if it ended.";

/** Picks the color of the status in the masthead. */
export type StatusTone = "off" | "ready" | "learning" | "moving" | "stopped";

/** The words for the present state of the machine. */
interface Words {
  /** A few words for the masthead, such as "Ready". */
  status: string;
  tone: StatusTone;
  /** What the user should know, or an empty string. */
  notice: string;
  /** Comes before the main action of any screen. */
  first: { label: string; command: Command; cost: string } | null;
}

/** Turns a state report into words. A locked or stopped machine asks first that the area is
 * clear. */
export function describeState(state: ArmState): Words {
  const notice = state.notice ?? "";
  if (state.mode === "locked" || state.mode === "stopped") {
    const isLocked = state.mode === "locked";
    return {
      status: isLocked ? "Locked" : "Stopped, holds still",
      tone: isLocked ? "off" : "stopped",
      notice: notice ? `${notice} ${SAFETY_CHECK}` : SAFETY_CHECK,
      first: {
        label: "The area is clear",
        command: { type: "area_is_clear" },
        cost: "This unlocks the motors. Nothing moves yet.",
      },
    };
  }
  return { ...doing(state), notice, first: null };
}

/** Returns the status of a machine that is unlocked. */
function doing({ mode, job, learning, running, busy }: ArmState): Pick<Words, "status" | "tone"> {
  if (mode === "guiding") return { status: "Follows your hand", tone: "moving" };
  if (job?.kind === "weigh_parts" && job.ask !== null) {
    return { status: "Waiting for you", tone: "ready" };
  }
  if (learning !== null) {
    const names = {
      learning: "Learning",
      look_at_joint: "Looking",
      touch_table: "Touching",
      weigh_parts: "Weighing",
    };
    const name = names[job?.kind ?? "learning"];
    return { status: `${name}: ${Math.round(learning * 100)}%`, tone: "learning" };
  }
  if (running?.paused) return { status: "Paused", tone: "ready" };
  if (running && running.step !== null) {
    return { status: `Step ${running.step + 1}`, tone: "moving" };
  }
  return running || busy ? { status: "Moving", tone: "moving" } : { status: "Ready", tone: "ready" };
}

/** The label of everything that shows the draft of a learning run. */
export const DRAFT_LABEL = "Learned so far";

/** Explains the pale sides of the solid shapes. */
export const UNSEEN_SIDES =
  "The pale sides of a part were not seen. The real part can be smaller there.";
