import { expect, test } from "vitest";
import { MotorTrace } from "./motorTrace";

const filled = (position: (step: number) => number | null, steps = 40) => {
  const trace = new MotorTrace();
  for (let step = 0; step < steps; step++) trace.push(step * 500, [0, position(step)]);
  return trace;
};

test("tells which motor moves now", () => {
  const trace = filled((step) => step * 0.1);
  expect(trace.isMoving(0)).toBe(false);
  expect(trace.isMoving(1)).toBe(true);
  expect(filled((step) => Math.min(step, 10) * 0.1).isMoving(1)).toBe(false);
});

test("noise of the sensor is not movement", () => {
  expect(filled((step) => (step % 2) * 0.0005).isMoving(1)).toBe(false);
});

test("samples that come too fast are left out", () => {
  const trace = new MotorTrace();
  expect(trace.push(0, [0])).toBe(true);
  expect(trace.push(100, [1])).toBe(false);
  expect(trace.push(300, [1])).toBe(true);
});

test("the newest sample is at the right, and a missing reading breaks the line", () => {
  expect(filled((step) => step).path(1, 200, 20)).toMatch(/L200\.0 0\.0$/);
  const broken = filled((step) => (step === 20 ? null : step)).path(1, 200, 20);
  expect(broken.match(/M/g)).toHaveLength(2);
  expect(new MotorTrace().path(0, 200, 20)).toBe("");
});

test("a small movement stays small beside an older large one", () => {
  const trace = new MotorTrace();
  for (let step = 0; step < 400; step++) {
    const position = step < 20 ? step / 10 : step === 399 ? 1.1 : 1;
    trace.push(step * 500, [position]);
  }
  const heights = [...trace.path(0, 200, 20).matchAll(/ ([\d.]+)(?=L|$)/g)].map(([, y]) => Number(y));
  expect(Math.max(...heights) - Math.min(...heights)).toBeLessThan(2);
});
