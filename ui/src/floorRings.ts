/** The ground of the 3D view: rings around the base that fade into the page. */

import {
  BufferGeometry,
  Color,
  Float32BufferAttribute,
  LineBasicMaterial,
  LineSegments,
} from "three";
import { GROUND, PAGE } from "./colors";

/** Number of rings, of spokes (lines from the middle) and of straight pieces per ring. */
const RINGS = 7;
const SPOKES = 12;
const SEGMENTS = 96;

/** Returns the lines of the ground in the x and y plane, out to `radius`. */
export function floorRings(radius: number): LineSegments {
  const places: number[] = [];
  const colors: number[] = [];
  const near = new Color(GROUND);
  const add = (share: number, turn: number) => {
    const angle = turn * 2 * Math.PI;
    places.push(radius * share * Math.cos(angle), radius * share * Math.sin(angle), 0);
    colors.push(...near.clone().lerp(new Color(PAGE), share ** 1.5).toArray());
  };
  for (let ring = 1; ring <= RINGS; ring++) {
    for (let segment = 0; segment < SEGMENTS; segment++) {
      add(ring / RINGS, segment / SEGMENTS);
      add(ring / RINGS, (segment + 1) / SEGMENTS);
    }
  }
  for (let spoke = 0; spoke < SPOKES; spoke++) {
    add(1 / RINGS, spoke / SPOKES);
    add(1, spoke / SPOKES);
  }
  const geometry = new BufferGeometry();
  geometry.setAttribute("position", new Float32BufferAttribute(places, 3));
  geometry.setAttribute("color", new Float32BufferAttribute(colors, 3));
  return new LineSegments(geometry, new LineBasicMaterial({ vertexColors: true }));
}
