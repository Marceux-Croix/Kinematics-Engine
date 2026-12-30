/** Draws around each joint how far it can go, and a dot where it is now. A turning
 * joint gets a part of a ring, and a sliding joint gets a line. */

import {
  CatmullRomCurve3,
  Group,
  LineCurve3,
  Matrix4,
  Mesh,
  MeshBasicMaterial,
  Quaternion,
  SphereGeometry,
  TubeGeometry,
  Vector3,
} from "three";
import { NOT_KNOWN, PRIMARY } from "./colors";
import { linkPoses } from "./kinematics";
import type { Joint, Mechanism } from "./protocol";

/** Radius of a ring as a share of the size of the machine. */
const RING = 0.17;
/** A ring is at least this many times as wide as the parts at its joint. */
const CLEAR_OF_PART = 1.3;
/** Thickness of the ring and radius of the dot, as shares of the size of the machine. */
const THICK = 0.005;
const DOT = 0.016;
/** On a screen where the user moves the machine, only the held joint is clear. */
const QUIET = 0.28;
/** Opacity of a ring that must be seen. */
const CLEAR = 0.95;
const FULL = 2 * Math.PI;

/** The drawing of the range of one joint. */
interface Ring {
  joint: number;
  group: Group;
  dot: Mesh;
  /** Returns where the dot is at a joint position, in the frame of the joint. */
  place(position: number): Vector3;
}

/** The rings and lines of all joints of a model. */
export class RangeRings {
  readonly group = new Group();
  private readonly rings: Ring[];

  /** `size` is the radius of the machine, which sets the size of the drawings. */
  constructor(
    private readonly model: Mechanism,
    size: number,
    /** Draws only the joints of this kind, or all of them. */
    only: Joint["kind"]["value"] | null = null,
  ) {
    this.rings = model.joints.flatMap(({ kind }, index) =>
      kind.value === "fixed" || (only && kind.value !== only)
        ? []
        : [this.ring(model.joints[index]!, index, size)],
    );
    for (const { group } of this.rings) this.group.add(group);
  }

  /** Moves each ring with its parent link, and each dot to its joint position. */
  place(positions: number[]): void {
    const poses = linkPoses(this.model, positions);
    for (const { joint, group, dot, place } of this.rings) {
      const { parent, origin } = this.model.joints[joint]!;
      const { rotation, translation } = origin.value;
      const own = new Matrix4().compose(
        new Vector3(...translation),
        new Quaternion(...rotation),
        new Vector3(1, 1, 1),
      );
      group.matrix.multiplyMatrices(poses[parent]!, own);
      group.matrixWorldNeedsUpdate = true;
      dot.position.copy(place(positions[joint] ?? 0));
    }
  }

  /** Shows all rings clearly, or only the ring of the held joint. */
  emphasize(all: boolean, held: number | null): void {
    for (const { joint, group } of this.rings) {
      for (const each of group.children as Mesh<TubeGeometry, MeshBasicMaterial>[]) {
        each.material.opacity = all || joint === held ? CLEAR : QUIET;
      }
    }
  }

  /** Frees the graphics memory and removes the rings from the scene. */
  dispose(): void {
    this.group.traverse((each) => {
      if (!(each instanceof Mesh)) return;
      each.geometry.dispose();
      each.material.dispose();
    });
    this.group.removeFromParent();
  }

  /** Makes the drawing of one joint. */
  private ring(joint: Joint, index: number, size: number): Ring {
    const axis = new Vector3(...joint.axis.value).normalize();
    const [low, high] = joint.range.value;
    const toward = this.towardLink(joint, axis).multiplyScalar(this.ringRadius(joint, size));
    const isTurning = joint.kind.value === "rotating";
    const place = (position: number) =>
      isTurning
        ? toward.clone().applyAxisAngle(axis, position)
        : axis.clone().multiplyScalar(position).add(toward);
    const end = isTurning ? Math.min(high, low + FULL) : high;
    const steps = isTurning ? Math.max(8, Math.ceil((end - low) * 16)) : 1;
    const points = Array.from({ length: steps + 1 }, (_, step) =>
      place(low + ((end - low) * step) / steps),
    );
    const curve = isTurning ? new CatmullRomCurve3(points) : new LineCurve3(points[0]!, points[1]!);
    const color = joint.axis.status === "unknown" ? NOT_KNOWN : PRIMARY;
    const material = () => new MeshBasicMaterial({ color, transparent: true, opacity: CLEAR });
    const line = new Mesh(new TubeGeometry(curve, steps, size * THICK, 8), material());
    const dot = new Mesh(new SphereGeometry(size * DOT, 16, 12), material());
    const group = new Group();
    group.matrixAutoUpdate = false;
    group.add(line, dot);
    return { joint: index, group, dot, place };
  }

  /** Returns the radius of a ring, wide enough to clear the parts at the joint. */
  private ringRadius({ parent, child }: Joint, size: number): number {
    const parts = [parent, child].flatMap((link) => this.model.links[link]?.shape ?? []);
    const thickest = Math.max(0, ...parts.map(([, , radius]) => radius));
    return Math.max(size * RING, thickest * CLEAR_OF_PART);
  }

  /** Returns a vector of length 1 at right angles to the axis, toward the farthest point of the
   * link that the joint moves, so that the dot is beside the link. */
  private towardLink(joint: Joint, axis: Vector3): Vector3 {
    const far = new Vector3();
    for (const [start, end] of this.model.links[joint.child]?.shape ?? []) {
      for (const point of [start, end]) {
        const place = new Vector3(...point).projectOnPlane(axis);
        if (place.lengthSq() > far.lengthSq()) far.copy(place);
      }
    }
    if (far.lengthSq() < 1e-12) {
      const other = Math.abs(axis.z) < 0.9 ? new Vector3(0, 0, 1) : new Vector3(1, 0, 0);
      far.copy(other.projectOnPlane(axis));
    }
    return far.normalize();
  }
}
