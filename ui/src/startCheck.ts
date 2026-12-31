/** What the head of the side column says while the start position of a machine with motors that
 * only count their steps is not sure. Until then the machine is not driven. */

import type { MainAction } from "./panels/panel";
import type { ArmState, Command } from "./protocol";

/** A person says that the machine stands where its learning began. */
export const STANDS_THERE: Command = { type: "stands_at_start", it_stands_there: true };

/** The words and the main button for the check, or null when none is needed. The button is null
 * while the program looks or the machine moves for the check. */
export function startCheck(state: ArmState): { text: string; action: MainAction | null } | null {
  const check = state.start_check;
  if (!check || state.learning !== null) return null;
  if (check.looks) return { text: "The program compares the pictures with the start position.", action: null };
  if (state.busy) return { text: state.notice ?? check.why, action: null };
  const look: MainAction = {
    label: "Check the start position",
    command: { type: "check_start" },
    cost: check.moves
      ? "The machine goes slowly to its start position and looks. Stop ends it."
      : "The program looks at the pictures. Nothing moves.",
  };
  const confirm: MainAction = {
    label: "It stands in the start position",
    command: STANDS_THERE,
    cost: "Press this only when the machine stands exactly where the learning began. Otherwise it can hit something.",
  };
  return { text: check.why, action: check.can_look ? look : confirm };
}
