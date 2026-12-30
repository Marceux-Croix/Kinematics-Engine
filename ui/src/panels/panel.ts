/** What every screen has: its words, a part of the page, and one main action. */

import type { ArmState, Command, Hello } from "../protocol";

/** The one main button of a screen. */
export interface MainAction {
  /** The words on the button. */
  label: string;
  /** What a press costs, in one short sentence below the button. */
  cost?: string;
  /** The command that a press sends. */
  command?: Command;
  /** What a press does in the window itself, for an action without a command. */
  act?: () => void;
  /** A question that the user answers with the main button, or says no to. */
  ask?: string;
  /** Runs when the user says no; with it, the button "Not now" shows. */
  cancel?: () => void;
}

/** Comes first on each screen that needs the cameras, after one was moved. */
export const LOOK_AGAIN: MainAction = {
  label: "Look again",
  command: { type: "look_again" },
  cost: "The machine goes to its first position and finds the camera's new place.",
};

/** One screen of the window. */
export interface Panel {
  /** The name on its button in the masthead. */
  readonly name: string;
  /** Whether the screen is empty until the machine knows itself. */
  readonly needsModel: boolean;
  /** Whether the 3D view shows clearly how far every joint can go. */
  readonly showsRanges: boolean;
  /** What the user can do in the 3D view here. */
  readonly hint: string;
  /** The part of the page that shows this screen. */
  readonly element: HTMLElement;
  /** Returns the title and text for the present state. */
  head(state: ArmState, hello: Hello): { title: string; lead: string };
  /** Something in the model, the sequence or the cameras changed. */
  hello(message: Hello): void;
  /** The machine sent a new state report. */
  state(state: ArmState): void;
  /** Returns the main button for the present state, or null for none. */
  action(state: ArmState, hello: Hello): MainAction | null;
  /** The program did not accept the last command. */
  refused?(): void;
  /** The joints that the 3D view marks while this screen is open. */
  marks?(): number[];
}
