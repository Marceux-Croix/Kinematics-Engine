/** Everything of one machine that the 3D view draws: its parts, the ghost of its goal,
 * the ranges of its joints and the pins of its loops. */

import { Group, type Matrix4 } from "three";
import { ArmMesh } from "./armMesh";
import { bodyGeometry } from "./bodyGeometry";
import { LoopPins } from "./loopPins";
import type { Mechanism } from "./protocol";
import { RangeRings } from "./rangeRings";

/** All drawings of one model in the 3D view. */
export class MachineMesh {
  readonly group = new Group();
  readonly arm: ArmMesh;
  /** A draft has no goal. */
  readonly ghost: ArmMesh | null;
  readonly rings: RangeRings;
  private readonly pins: LoopPins;

  /** `size` is the radius of the machine. A draft is put where `draftAt` says. */
  constructor(model: Mechanism, size: number, draftAt: Matrix4 | null) {
    // A surface has many triangles: it is built once, and drawn twice.
    const bodies = model.links.map(({ body }) => bodyGeometry(body));
    this.arm = new ArmMesh(model, false, bodies);
    this.ghost = draftAt ? null : new ArmMesh(model, true, bodies);
    // The ranges of a draft are only where its joints have been, so it shows none but
    // the tracks of its slides.
    this.rings = new RangeRings(model, size, draftAt ? "sliding" : null);
    this.pins = new LoopPins(model, size);
    this.group.add(this.arm.group, this.rings.group, this.pins.group);
    if (this.ghost) this.group.add(this.ghost.group);
    if (draftAt) {
      this.group.matrixAutoUpdate = false;
      this.group.matrix.copy(draftAt);
    }
  }

  /** Moves the parts, not the ghost, which shows where they shall go. */
  place(positions: number[]): void {
    this.arm.place(positions);
    this.rings.place(positions);
    this.pins.place(positions);
  }

  /** Frees the graphics memory and removes the machine from the scene. */
  dispose(): void {
    this.arm.dispose();
    this.ghost?.dispose();
    this.rings.dispose();
    this.pins.dispose();
    this.group.removeFromParent();
  }
}
