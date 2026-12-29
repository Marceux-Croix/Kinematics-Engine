import { expect, test } from "vitest";
import { ballAt, TipChoice } from "./tipChoice";

test("a command names a tip only when there are several", () => {
  const choice = new TipChoice();
  expect(choice.named(1)).toBeUndefined();
  expect(choice.of(4)).toBe(3);
  choice.choose(1);
  expect(choice.named(4)).toBe(1);
  expect(choice.named(4, 2)).toBe(2);
  // Another machine may have fewer tips than the one before.
  expect(choice.of(1)).toBe(0);
});

test("a press meets the nearest ball that the camera sees", () => {
  const tip = (seen: [number, number] | null) => ({ place: [0, 0, 0] as [number, number, number], seen: [seen] });
  const tips = [tip([0.5, 0.5]), tip([0.52, 0.5]), tip(null)];
  expect(ballAt(tips, 0, [0.519, 0.5], [400, 300])).toBe(1);
  expect(ballAt(tips, 0, [0.9, 0.9], [400, 300])).toBeNull();
  expect(ballAt(tips, 1, [0.5, 0.5], [400, 300])).toBeNull();
});
