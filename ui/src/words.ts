/** Says what the arm is doing, and what must come first. */

import type { ArmState, Command } from "./protocol";

interface Words {
  status: string;
  notice: string;
  /** Comes before the main action of any screen. */
  first: { label: string; command: Command } | null;
}

export function describeState(state: ArmState): Words {
  const notice = state.notice ?? "";
  if (state.mode === "locked" || state.mode === "stopped") {
    const status = state.mode === "locked" ? "The arm is locked." : "Stopped. The arm holds still.";
    const ask = "Check that nobody is near the arm and that you can reach its power switch.";
    return {
      status,
      notice: notice ? `${notice} ${ask}` : ask,
      first: { label: "The area is clear", command: { type: "area_is_clear" } },
    };
  }
  return { status: doing(state), notice, first: null };
}

function doing({ mode, learning, running, busy }: ArmState): string {
  if (mode === "guiding") return "Move the arm with your hand. It holds itself up.";
  if (learning !== null) return `Learning: ${Math.round(learning * 100)}%`;
  if (running?.paused) return "Paused";
  if (running && running.step !== null) return `Step ${running.step + 1}`;
  return running || busy ? "Moving" : "Ready";
}
