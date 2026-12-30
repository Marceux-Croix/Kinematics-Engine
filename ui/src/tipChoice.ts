/** Which tip the clicks and the buttons move, and which ball a press meets. */

import type { TipMark } from "./protocol";

/** How near a press must be to a ball, in pixels of the screen. */
const NEAR = 16;

/** The tip that the user chose. The 3D view and the pictures share one. */
export class TipChoice {
  private chosen: number | null = null;

  /** Chooses a tip by its number in the state report. */
  choose(tip: number): void {
    this.chosen = tip;
  }

  /** The chosen tip among `count`, or the last one, which ends the longest branch
   * of most machines. */
  of(count: number): number {
    return this.chosen !== null && this.chosen < count ? this.chosen : count - 1;
  }

  /** How a command names the tip. A machine with one tip needs no name. */
  named(count: number, tip = this.of(count)): number | undefined {
    return count > 1 ? tip : undefined;
  }
}

/** The tip whose ball lies under a place of a picture, given as fractions. */
export function ballAt(
  tips: TipMark[],
  camera: number,
  [x, y]: [number, number],
  [width, height]: [number, number],
): number | null {
  let best: number | null = null;
  let nearest = NEAR;
  tips.forEach(({ seen }, tip) => {
    const at = seen[camera];
    if (!at) return;
    const away = Math.hypot((at[0] - x) * width, (at[1] - y) * height);
    if (away <= nearest) [best, nearest] = [tip, away];
  });
  return best;
}
