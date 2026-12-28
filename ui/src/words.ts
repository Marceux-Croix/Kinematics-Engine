/** Says what the arm is doing and what the user can do next. */

import type { ArmState, Command } from "./protocol";

interface Words {
  status: string;
  notice: string;
  action: { label: string; command: Command } | null;
}

const MOVING = 0.01;

export function describeState(state: ArmState, learned: boolean): Words {
  const notice = state.notice ?? "";
  if (state.mode !== "ready") {
    const status = state.mode === "locked" ? "The arm is locked." : "Stopped. The arm holds still.";
    const ask = "Check that nobody is near the arm and that you can reach its power switch.";
    return {
      status,
      notice: notice ? `${notice} ${ask}` : ask,
      action: { label: "The area is clear", command: { type: "area_is_clear" } },
    };
  }
  if (state.learning !== null) {
    const percent = Math.round(state.learning * 100);
    const status = percent < 90 ? `Learning the arm: ${percent}%` : "Working out the answer";
    return { status, notice, action: null };
  }
  const moving = state.joints.some(
    (position, joint) => Math.abs((state.goals[joint] ?? position ?? 0) - (position ?? 0)) > MOVING,
  );
  const ready = learned ? "Learned. Click a place in a picture to move the tip there." : "Ready";
  return {
    status: moving ? "Moving" : ready,
    notice,
    action: { label: learned ? "Learn again" : "Learn this arm", command: { type: "learn" } },
  };
}
