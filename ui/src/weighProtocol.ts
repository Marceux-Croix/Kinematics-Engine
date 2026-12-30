/** The weights of the parts in the messages. They mirror the Rust types of the protocol crate.
 * Joints and links are numbered from 0. */

/** What the readings tell about one segment (the part that one joint adds). */
export interface SegmentWeight {
  joints: number[];
  links: number[];
  grams: number | null;
  error_grams: number | null;
  /** In proportion only: the share of the weight of all parts, from 0 to 1. */
  share: number | null;
  /** What is not told, and why. */
  reason: string | null;
}

/** The estimate for one part alone. */
export interface PartWeighed {
  link: number;
  grams: number | null;
  error_grams: number | null;
  share: number | null;
  error_share: number | null;
  /** The value is only a guess. Otherwise it is an estimate. */
  guess: boolean;
  reason: string;
}

export interface Weighing {
  /** There are no grams, only shares. */
  proportions: boolean;
  segments: SegmentWeight[];
  parts: PartWeighed[];
  /** What a reader of the numbers must know. */
  note: string;
}

/** What the window can ask of the weighing. */
export type WeighCommand =
  | { type: "weigh_parts"; area_is_clear: boolean; known_grams: number | null }
  | { type: "weight_is_fastened"; on: boolean };
