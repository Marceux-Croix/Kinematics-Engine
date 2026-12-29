/** What every screen has: its words, a part of the page, and one main action. */

import type { ArmState, Command, Hello } from "../protocol";

export interface MainAction {
  label: string;
  /** What a press costs, in one short sentence below the button. */
  cost?: string;
  command?: Command;
  /** Used in place of a command that the program can do by itself. */
  act?: () => void;
  /** A question that the user answers with this action, or with `cancel`. */
  ask?: string;
  cancel?: () => void;
}

/** Comes first on each screen that needs the cameras, after one was moved. */
export const LOOK_AGAIN: MainAction = {
  label: "Look again",
  command: { type: "look_again" },
  cost: "The machine goes to its first position and finds the camera's new place.",
};

export interface Panel {
  readonly name: string;
  /** Whether the screen is empty until the machine knows itself. */
  readonly needsModel: boolean;
  /** Whether the 3D view shows clearly how far every joint can go. */
  readonly showsRanges: boolean;
  /** What the user can do in the 3D view here. */
  readonly hint: string;
  readonly element: HTMLElement;
  head(state: ArmState, hello: Hello): { title: string; lead: string };
  /** Something in the model, the sequence or the cameras changed. */
  hello(message: Hello): void;
  state(state: ArmState): void;
  action(state: ArmState, hello: Hello): MainAction | null;
}
