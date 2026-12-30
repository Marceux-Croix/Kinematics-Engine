/** What the learned model does not know about each motor, in words, for example that
 * the cameras see nothing move with it. */

import { sentence } from "./jointFacts";
import type { Mechanism } from "./protocol";

/** Joins the notes of all motors into one text. Empty when there are none. */
export function motorNotes(model: Mechanism | null): string {
  const notes = Object.entries(model?.motor_notes ?? {});
  return notes.map(([motor, note]) => `Motor ${motor}: ${sentence(note)}`).join(" ");
}
