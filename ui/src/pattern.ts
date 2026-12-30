/** Random black and white cells, which a camera can follow well from any side. No two
 * places look alike, so the pattern needs no code in it. */

/** Returns rows of cells; true is black. The same seed always gives the same pattern. */
export function pattern(seed: number, columns: number, rows: number): boolean[][] {
  let state = (seed * 2654435761) >>> 0 || 1;
  const next = () => {
    // Marsaglia's xorshift generator (2003).
    state ^= state << 13;
    state ^= state >>> 17;
    state ^= state << 5;
    state >>>= 0;
    return state / 2 ** 32;
  };
  for (let i = 0; i < 8; i++) next();
  return Array.from({ length: rows }, () => Array.from({ length: columns }, () => next() < 0.5));
}
