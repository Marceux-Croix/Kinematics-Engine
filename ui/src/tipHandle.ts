/** The ball at the tip that the user drags to a new place. */

import {
  Mesh,
  MeshBasicMaterial,
  Plane,
  SphereGeometry,
  Vector3,
  type Camera,
  type Raycaster,
} from "three";
import { PRIMARY } from "./colors";
import type { Triple } from "./protocol";

/** Radius as a share of the distance to the viewer, so it stays easy to hit. */
const SIZE = 0.014;

export class TipHandle {
  readonly ball = new Mesh(
    new SphereGeometry(1, 24, 16),
    new MeshBasicMaterial({ color: PRIMARY, depthTest: false, transparent: true, opacity: 0.85 }),
  );
  private plane: Plane | null = null;

  constructor() {
    this.ball.renderOrder = 2;
    this.ball.visible = false;
  }

  /** The tip that clicks and the buttons move is drawn solid. */
  setChosen(isChosen: boolean): void {
    this.ball.material.opacity = isChosen ? 0.95 : 0.45;
  }

  get isHeld(): boolean {
    return this.plane !== null;
  }

  /** Follows the tip, but not while the user drags the ball. */
  follow(tip: Triple | null): void {
    if (this.isHeld) return;
    this.ball.visible = tip !== null;
    if (tip) this.ball.position.set(...tip);
  }

  resize(camera: Camera): void {
    this.ball.scale.setScalar(SIZE * camera.position.distanceTo(this.ball.position));
  }

  /** The ball then moves in the plane that faces the viewer. */
  grab(camera: Camera): void {
    const toward = camera.getWorldDirection(new Vector3());
    this.plane = new Plane().setFromNormalAndCoplanarPoint(toward, this.ball.position);
  }

  drag(ray: Raycaster): void {
    const place = this.plane && ray.ray.intersectPlane(this.plane, new Vector3());
    if (place) this.ball.position.copy(place);
  }

  /** Returns the place where the ball was let go. */
  drop(): Triple {
    this.plane = null;
    return this.ball.position.toArray();
  }

  cancel(): void {
    this.plane = null;
  }
}
