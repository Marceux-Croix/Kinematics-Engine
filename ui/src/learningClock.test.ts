import { expect, test } from "vitest";
import { LearningClock, minutes } from "./learningClock";

test("counts from the start that it saw, and keeps the time after the end", () => {
  const clock = new LearningClock();
  clock.update(false, 0);
  clock.update(true, 1000);
  expect(clock.elapsed(4000)).toBe(3000);
  clock.update(false, 9000);
  expect(clock.elapsed(99000)).toBe(8000);
});

test("does not guess when the window opened during the learning", () => {
  const clock = new LearningClock();
  clock.update(true, 1000);
  expect(clock.elapsed(4000)).toBeNull();
});

test("writes minutes and seconds", () => {
  expect(minutes(580_000)).toBe("9:40");
  expect(minutes(5_000)).toBe("0:05");
});
