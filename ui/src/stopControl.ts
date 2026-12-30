/** Stop: a click on the button, or the space bar from anywhere. */

/** Calls `stop` on a click of `button` and on a press of the space bar. */
export function connectStop(button: HTMLElement, stop: () => void): void {
  button.addEventListener("click", stop);
  // The space bar only ever stops, also when a button has the focus. In a text field
  // it is a space.
  for (const type of ["keydown", "keyup"] as const) {
    addEventListener(
      type,
      (event) => {
        const { target } = event;
        const writes = target instanceof HTMLInputElement && target.type === "text";
        if (event.code !== "Space" || writes) return;
        event.preventDefault();
        if (type === "keydown" && !event.repeat) stop();
      },
      { capture: true },
    );
  }
}
