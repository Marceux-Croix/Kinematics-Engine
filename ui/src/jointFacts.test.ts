import { expect, test } from "vitest";
import { jointFacts, sentence, summary } from "./jointFacts";
import type { Learned, Mechanism, Triple } from "./protocol";
import { joint, model } from "./testMachine";

const lost: Learned<Triple> = { value: [0, 0, 1], deviation: null, status: "unknown", reason: "no camera saw it move" };
const doubtful: Mechanism = { ...model, joints: [model.joints[0]!, { ...joint(1, [0, 1, 0]), axis: lost }] };

test("a joint that is not learned says so, with the reason", () => {
  const facts = jointFacts(doubtful.joints[1]!, undefined);
  expect(facts.isKnown).toBe(false);
  expect(facts.sure).toBe("Not learned");
  expect(facts.reason).toBe("No camera saw it move.");
});

test("a doubt about the range is shown for a learned joint too", () => {
  const range = { value: [-1, 1] as [number, number], deviation: null, status: "estimated" as const, reason: "Something is in the way." };
  expect(jointFacts({ ...joint(0, [0, 0, 1]), range }, undefined).reason).toBe("Something is in the way.");
});

test("the summary counts only the learned joints", () => {
  expect(summary(model)).toBe("All 2 joints are learned.");
  expect(summary(doubtful)).toContain("1 of 2 joints is learned.");
});

test("a reason becomes a sentence once", () => {
  expect(sentence("it hid")).toBe("It hid.");
  expect(sentence("It hid.")).toBe("It hid.");
});
