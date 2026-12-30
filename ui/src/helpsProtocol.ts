/** The optional helps in the messages. They mirror the Rust types of the protocol crate.
 * Joints are numbered from 0. */

/** How the axes of two joints lie to each other. */
export type Relation = "parallel" | "right_angle" | "meeting";

/** One fact besides the pictures, with what the program made of it. */
export type Fact = {
  /** Names the fact in `remove_fact` and `add_touch`. */
  id: number;
  status: "waiting" | "used" | "not_used";
  /** The verdict in words for the user. */
  text: string;
} & (
  | { kind: "length"; joints: [number, number]; millimeters: number; error: number }
  | { kind: "relation"; joints: [number, number]; relation: Relation; tolerance: number | null }
  | { kind: "table"; joint: number; contacts: number }
  | { kind: "mark"; joint: number; touches: number; error: number }
);

/** The one thing to do next, with its words for the user. */
export type Advice = { text: string } & (
  | { kind: "nothing" | "touch_table" }
  | { kind: "look_at_joint" | "touch_mark"; joint: number }
  | { kind: "measure_length" | "state_relation"; joints: [number, number] }
);

/** The state of the helps. */
export interface Helps {
  available: boolean;
  /** Why the helps cannot be used. */
  reason: string | null;
  /** Whether the program calculates the machine again now. */
  working: boolean;
  facts: Fact[];
  advice: Advice;
}

/** What the window can ask of the helps. */
export type HelpCommand =
  | { type: "look_at_joint"; joint: number }
  | { type: "touch_table"; only_the_table_is_near: boolean }
  | { type: "add_length"; joints: [number, number]; millimeters: number; error: number }
  | { type: "add_relation"; joints: [number, number]; relation: Relation }
  | { type: "add_touch"; joint: number; mark: number | null }
  | { type: "remove_fact"; id: number };
