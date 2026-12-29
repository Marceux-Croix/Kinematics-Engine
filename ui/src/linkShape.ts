/** Chooses how a part is drawn: as the shell around its followed points, or as the bar
 * of the model. This is for the eye only; plans and contact checks use the bars. */

import { Vector3 } from "three";
import type { Mechanism } from "./protocol";

/** With fewer points than this, nothing is known about the width of a part. */
const FEWEST = 8;
/** A point this many times as far from the middle as the usual point is left out, so
 * that one bad point does not make a huge part. */
const FAR = 3;
/** A part at least this wide, as a share of its length, is not a bar. */
const WIDE = 0.5;
/** The width and length of this decision leave out this share of the points at each
 * end, so that a few loose points do not make a bar look wide. */
const LOOSE = 0.1;
/** A flat cloud of points gets this thickness, as a share of its length. A shell
 * needs some, and no unseen side is added to it. */
const SLAB = 0.02;

/** The corners to put a shell around, in the link's own frame. Null for a part that is
 * long and thin, or that has too few points. */
export function shellOf(link: Mechanism["links"][number]): Vector3[] | null {
  const all = (link.points ?? [])
    .filter(({ status }) => status !== "unknown")
    .map(({ value }) => new Vector3(...value));
  if (all.length < FEWEST) return null;
  const middle = new Vector3(...[0, 1, 2].map((axis) => median(all.map((p) => p.getComponent(axis)))));
  const limit = FAR * median(all.map((point) => point.distanceTo(middle)));
  const points = all.filter((point) => point.distanceTo(middle) <= limit);
  if (points.length < FEWEST) return null;

  const center = points.reduce((sum, p) => sum.add(p), new Vector3()).divideScalar(points.length);
  const from = points.map((point) => point.clone().sub(center));
  // Along: toward the farthest point. Across: the largest way off that line.
  const along = longest(from).normalize();
  const off = longest(from.map((point) => point.clone().projectOnPlane(along)));
  const length = extent(from, along);
  const across = off.clone().normalize();
  const usual = extent(from, along, LOOSE);
  if (usual === 0 || extent(from, across, LOOSE) < WIDE * usual) return null;

  const flat = new Vector3().crossVectors(along, across);
  if (extent(from, flat) >= SLAB * length) return points;
  const half = flat.multiplyScalar((SLAB * length) / 2);
  return points.flatMap((point) => [point.clone().add(half), point.clone().sub(half)]);
}

const longest = (vectors: Vector3[]) =>
  vectors.reduce((best, each) => (each.lengthSq() > best.lengthSq() ? each : best)).clone();

function extent(points: Vector3[], direction: Vector3, loose = 0): number {
  const at = points.map((point) => point.dot(direction)).sort((a, b) => a - b);
  const left = Math.floor(at.length * loose);
  return at[at.length - 1 - left]! - at[left]!;
}

function median(values: number[]): number {
  const sorted = [...values].sort((a, b) => a - b);
  return sorted[Math.floor(sorted.length / 2)]!;
}
