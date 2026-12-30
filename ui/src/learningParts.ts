/** Turns the share of the learning that is done into the three parts of the work. */

/** At this share the program has seen enough. */
const SEEN = 0.6;
/** At this share the joints are known, and the search for their ends starts. */
const KNOWN = 0.65;

/** One of the three parts of the learning, as the window lists it. */
export interface Part {
  /** The name of the part. */
  title: string;
  /** What happens in this part. */
  words: string;
  /** Whether the part is finished, runs now or comes later. */
  state: "done" | "now" | "next";
  /** How much of this part is done, from 0 to 1. */
  done: number;
}

/** Returns the three parts for the share of the learning that is done (0 to 1) and the number of
 * joints. */
export function learningParts(share: number, joints: number): Part[] {
  const part = (title: string, words: string, from: number, to: number): Part => ({
    title,
    words,
    state: share >= to ? "done" : share >= from ? "now" : "next",
    done: Math.min(1, Math.max(0, (share - from) / (to - from))),
  });
  const ends = part("Find the joint limits", "Each joint moves slowly, with little force, until something stops it.", KNOWN, 1);
  if (ends.state === "now" && joints > 0) {
    // The program tells the share at the start of each joint.
    const joint = Math.min(joints, Math.round(ends.done * joints) + 1);
    ends.words = `Joint ${joint} of ${joints}. It moves slowly, with little force, until something stops it.`;
  }
  return [
    part("Move the motors", "Each motor moves a little. The program follows points in the pictures.", 0, SEEN),
    part("Calculate the joints", "The program finds where each joint is and how it moves.", SEEN, KNOWN),
    ends,
  ];
}
