/** Turns the solid shape of one part into triangles that the 3D view draws. */

import { BufferGeometry, Float32BufferAttribute, MathUtils } from "three";
import { toCreasedNormals } from "three/addons/utils/BufferGeometryUtils.js";
import { isBody } from "./bodyData";
import type { Body } from "./protocol";

/** Triangles that meet at a sharper angle than this keep an edge between them. A flat side and
 * the next one stay apart, and a round side looks round. */
const CREASE = MathUtils.degToRad(40);

/** Returns the surface of a body, or null when there is none that can be drawn. Group 0 holds
 * the triangles that a camera saw, group 1 the others, so that each can have its own color.
 * Triangle numbers therefore differ from those of the body. */
export function bodyGeometry(body: Body | undefined): BufferGeometry | null {
  if (!isBody(body)) return null;
  const { corners, triangles, seen } = body;
  const inOrder = (wanted: boolean) => triangles.filter((_, number) => !!seen[number] === wanted);
  const first = inOrder(true);
  const second = inOrder(false);
  // Each triangle gets its own three corners, so that an edge can have two normals.
  const positions = [...first, ...second].flatMap((triangle) =>
    triangle.flatMap((corner) => corners[corner]!),
  );
  const geometry = new BufferGeometry();
  geometry.setAttribute("position", new Float32BufferAttribute(positions, 3));
  geometry.addGroup(0, 3 * first.length, 0);
  geometry.addGroup(3 * first.length, 3 * second.length, 1);
  return toCreasedNormals(geometry, CREASE);
}
