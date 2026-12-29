/** Says what the machine is doing, and what must come first. */

import type { ArmState, Command } from "./protocol";

export const SAFETY_CHECK =
  "Check that nobody is near the machine and that you can reach its power switch.";
export const NO_CONNECTION =
  "This window lost the program, so its Stop button has no effect. Use the power switch if you must stop the machine. Start the workbench program again if it ended.";

export type StatusTone = "off" | "ready" | "learning" | "moving" | "stopped";

interface Words {
  status: string;
  tone: StatusTone;
  notice: string;
  /** Comes before the main action of any screen. */
  first: { label: string; command: Command; cost: string } | null;
}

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

function doing({ mode, learning, running, busy }: ArmState): Pick<Words, "status" | "tone"> {
  if (mode === "guiding") return { status: "Follows your hand", tone: "moving" };
  if (learning !== null) {
    return { status: `Learning: ${Math.round(learning * 100)}%`, tone: "learning" };
  }
  if (running?.paused) return { status: "Paused", tone: "ready" };
  if (running && running.step !== null) {
    return { status: `Step ${running.step + 1}`, tone: "moving" };
  }
  return running || busy ? { status: "Moving", tone: "moving" } : { status: "Ready", tone: "ready" };
}

/** The label of everything that shows the draft of a learning run. */
export const DRAFT_LABEL = "What it understands so far";
