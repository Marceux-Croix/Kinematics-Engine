/** Edits the steps of a sequence. Each function returns a new sequence. */

import type { Sequence, Step } from "./protocol";

export function describe(step: Step): string {
  switch (step.do) {
    case "pose":
      return "Move to a saved position";
    case "tip":
      return "Bring the tip to a place";
    case "tips":
      return step.targets.length === 1
        ? "Bring one tip to a place"
        : `Bring ${step.targets.length} tips to their places`;
    case "path":
      return `Follow the shown path, ${step.seconds.toFixed(1)} s`;
    case "gripper":
      return step.open ? "Open the grip" : "Close the grip";
    case "wait":
      return `Wait ${step.seconds} s`;
    case "repeat": {
      const steps = step.last === 1 ? "the step" : `the ${step.last} steps`;
      return `Repeat ${steps} before this, ${step.times} more ${step.times === 1 ? "time" : "times"}`;
    }
  }
}

const withSteps = (sequence: Sequence, steps: Step[]): Sequence => ({ ...sequence, steps });

export const add = (sequence: Sequence, step: Step): Sequence =>
  withSteps(sequence, [...sequence.steps, step]);

export const remove = (sequence: Sequence, index: number): Sequence =>
  withSteps(sequence, sequence.steps.filter((_, other) => other !== index));

export const change = (sequence: Sequence, index: number, step: Step): Sequence =>
  withSteps(sequence, sequence.steps.map((old, other) => (other === index ? step : old)));

/** Moves a step up (-1) or down (1). */
export function move(sequence: Sequence, index: number, by: -1 | 1): Sequence {
  const steps = [...sequence.steps];
  const other = index + by;
  if (!steps[index] || !steps[other]) return sequence;
  [steps[index], steps[other]] = [steps[other], steps[index]];
  return withSteps(sequence, steps);
}
