import { expect, test } from "vitest";
import { deviceNotes } from "./deviceNotes";
import { slide } from "./testMachines";

test("motors with a note and channels without a part are named", () => {
  const heat = { id: "h1", quantity: "heat", unit: "fraction", range: [0, 1] as [number, number] };
  const lines = deviceNotes(slide, [heat], [{ ...heat, id: "t1", quantity: "temperature" }]);
  expect(lines).toEqual([
    "Motor 2: The cameras see nothing move with it.",
    "Output: Heat (h1)",
    "Input: Temperature (t1)",
  ]);
  expect(deviceNotes(null, [], [])).toEqual([]);
});
