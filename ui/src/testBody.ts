/** A solid shape for the tests: a block, and the two-joint machine that carries it. */

import type { Body, Mechanism, Triple } from "./protocol";
import { model } from "./testMachine";

/** A block from the origin of its link to `size`. No camera saw its top (the last two
 * triangles). Triangles turn counterclockwise from outside. */
export function block([x, y, z]: Triple = [0.1, 0.1, 0.2]): Body {
  const corners = [0, 1, 2, 3, 4, 5, 6, 7].map(
    (n): Triple => [n & 1 ? x : 0, n & 2 ? y : 0, n & 4 ? z : 0],
  );
  const sides = [[0, 2, 3, 1], [0, 1, 5, 4], [1, 3, 7, 5], [3, 2, 6, 7], [2, 0, 4, 6], [4, 5, 7, 6]];
  const triangles = sides.flatMap(([a, b, c, d]): Body["triangles"] => [
    [a!, b!, c!],
    [a!, c!, d!],
  ]);
  return { corners, triangles, seen: triangles.map((_, n) => n < 10), capsules: [] };
}

/** The machine of testMachine.ts, with this body on its second link. */
export const withBody = (body: Body | undefined): Mechanism => ({
  ...model,
  links: model.links.map((link, index) => (index === 1 && body ? { ...link, body } : link)),
});
