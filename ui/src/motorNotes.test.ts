import { expect, test } from "vitest";
import { motorNotes } from "./motorNotes";

test("each motor with a note is named with it", () => {
  const notes = { "1": "this motor did not move, so nothing is known about it", "3": "the camera sees nothing move with this motor" };
  expect(motorNotes({ links: [], joints: [], motor_notes: notes })).toBe(
    "Motor 1: This motor did not move, so nothing is known about it. Motor 3: The camera sees nothing move with this motor.",
  );
  expect(motorNotes({ links: [], joints: [] })).toBe("");
  expect(motorNotes(null)).toBe("");
});
