/** Reads the solid shape of a part: whether it can be drawn, and what it says about doubt. */

import type { Body, Mechanism } from "./protocol";

const isTriple = (value: unknown, fits: (each: number) => boolean) =>
  Array.isArray(value) && value.length === 3 && value.every(fits);

/** Whether a body has a surface that can be drawn. A shape that does not fit together is
 * treated as absent, so that the part keeps its bars. */
export function isBody(body: Body | null | undefined): body is Body {
  const { corners, triangles, seen } = body ?? {};
  if (!Array.isArray(corners) || !Array.isArray(triangles) || !Array.isArray(seen)) return false;
  const isCorner = (number: number) =>
    Number.isInteger(number) && number >= 0 && number < corners.length;
  return (
    triangles.length > 0 &&
    seen.length === triangles.length &&
    corners.every((corner) => isTriple(corner, Number.isFinite)) &&
    triangles.every((triangle) => isTriple(triangle, isCorner))
  );
}

/** Whether a drawn shape of the model has a side that no camera saw. */
export function hasUnseen(model: Mechanism | null): boolean {
  return (model?.links ?? []).some(({ body }) => isBody(body) && body.seen.includes(false));
}
