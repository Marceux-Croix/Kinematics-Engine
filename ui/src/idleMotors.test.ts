import { expect, test } from "vitest";
import { idleMotors } from "./idleMotors";

const model = (terms: { motor: string; joint: number; ratio: number }[]) => ({
  links: [],
  joints: [],
  actuators: [{ address: "1" }, { address: "2" }],
  actuation: { terms },
});

test("a motor that moves no part is named", () => {
  const one = [{ motor: "1", joint: 0, ratio: 1 }];
  expect(idleMotors(model(one))).toBe("Motor 2 moves nothing that the cameras can see.");
  expect(idleMotors(model([]))).toBe("Motors 1, 2 move nothing that the cameras can see.");
  expect(idleMotors(model([...one, { motor: "2", joint: 1, ratio: -1 }]))).toBe("");
  expect(idleMotors(null)).toBe("");
});
