/** Turns the share of the learning that is done into the three parts of the work. */

/** At this share the program has seen enough. */
const SEEN = 0.6;
/** At this share the joints are known, and the search for their ends starts. */
const KNOWN = 0.65;

export interface Part {
  title: string;
  words: string;
  state: "done" | "now" | "next";
  /** How much of this part is done, from 0 to 1. */
  done: number;
}

export function learningParts(share: number, joints: number): Part[] {
  const part = (title: string, words: string, from: number, to: number): Part => ({
    title,
    words,
    state: share >= to ? "done" : share >= from ? "now" : "next",
    done: Math.min(1, Math.max(0, (share - from) / (to - from))),
  });
  const ends = part("Feel for the ends", "It turns each joint slowly, with little force, until the joint stops.", KNOWN, 1);
  if (ends.state === "now" && joints > 0) {
    // The program tells the share at the start of each joint.
    const joint = Math.min(joints, Math.round(ends.done * joints) + 1);
    ends.words = `Joint ${joint} of ${joints}. It moves slowly, with little force, until the joint stops.`;
  }
  return [
    part("Move and watch", "It moves the motors a little and follows points in the pictures.", 0, SEEN),
    part("Work out the joints", "It finds the joints and the axes that explain all the pictures.", SEEN, KNOWN),
    ends,
  ];
}
