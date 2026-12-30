/** The balls of all tips in the 3D view. */

import type { Camera, Raycaster, Scene } from "three";
import type { TipMark, Triple } from "./protocol";
import type { TipChoice } from "./tipChoice";
import { TipHandle } from "./tipHandle";

/** Makes, moves and picks one ball per tip. */
export class TipHandles {
  private readonly handles: TipHandle[] = [];
  /** The tip whose ball is held, or null. */
  private held: number | null = null;

  constructor(
    private readonly scene: Scene,
    private readonly choice: TipChoice,
  ) {}

  /** Whether the user holds a ball. */
  get isHeld(): boolean {
    return this.held !== null;
  }

  /** Moves the balls to the tips, and makes new balls when there are more tips. */
  follow(tips: TipMark[]): void {
    while (this.handles.length < tips.length) {
      const handle = new TipHandle();
      this.scene.add(handle.ball);
      this.handles.push(handle);
    }
    this.handles.forEach((handle, tip) => handle.follow(tips[tip]?.place ?? null));
    this.mark(tips.length);
  }

  /** Returns the tip whose ball the ray from the pointer meets, or null. */
  at(ray: Raycaster): number | null {
    const tip = this.handles.findIndex(
      ({ ball }) => ball.visible && ray.intersectObject(ball).length > 0,
    );
    return tip < 0 ? null : tip;
  }

  /** Takes hold of a ball, which also chooses its tip. */
  grab(ray: Raycaster, camera: Camera): boolean {
    const tip = this.at(ray);
    if (tip === null) return false;
    this.held = tip;
    this.choice.choose(tip);
    this.mark(this.handles.filter(({ ball }) => ball.visible).length);
    this.handles[tip]!.grab(camera);
    return true;
  }

  /** Moves the held ball under the pointer. */
  drag(ray: Raycaster): void {
    if (this.held !== null) this.handles[this.held]!.drag(ray);
  }

  /** Lets go of the ball and returns its tip and new place, or null when none was held. */
  drop(): { tip: number; place: Triple } | null {
    const tip = this.held;
    this.held = null;
    return tip === null ? null : { tip, place: this.handles[tip]!.drop() };
  }

  /** Lets go without a move. Returns whether a ball was held. */
  cancel(): boolean {
    if (this.held === null) return false;
    this.handles[this.held]!.cancel();
    this.held = null;
    return true;
  }

  /** Keeps every ball the same size on screen. */
  resize(camera: Camera): void {
    for (const handle of this.handles) handle.resize(camera);
  }

  /** Draws the chosen tip solid and the others pale. `count` is the number of tips. */
  private mark(count: number): void {
    const chosen = this.choice.of(count);
    this.handles.forEach((handle, tip) => handle.setChosen(tip === chosen));
  }
}
