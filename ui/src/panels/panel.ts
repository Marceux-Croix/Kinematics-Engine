/** What every screen has: a part of the page, and one main action. */

import type { ArmState, Command, Hello } from "../protocol";

export interface MainAction {
  label: string;
  command?: Command;
  /** Used in place of a command that the program can do by itself. */
  act?: () => void;
}

export interface Panel {
  readonly name: string;
  /** What the user can do in the 3D view here. */
  readonly hint: string;
  readonly element: HTMLElement;
  /** Something in the model, the sequence or the cameras changed. */
  hello(message: Hello): void;
  state(state: ArmState): void;
  action(state: ArmState, hello: Hello): MainAction | null;
}
