/** A button that repeats its command while it is held, and tells when it is let
 * go. The program also stops the machine when the repeats stop. */

/** Time between two repeats while a button is held, in milliseconds. */
const EVERY_MS = 100;

/** Makes a button that calls `onHold` at once and then again and again while it is held (pointer or
 * Enter key), and `onRelease` once at the end. */
export function heldButton(label: string, onHold: () => void, onRelease: () => void) {
  const button = document.createElement("button");
  button.type = "button";
  button.className = "btn held";
  button.textContent = label;
  let timer: ReturnType<typeof setInterval> | undefined;
  const release = () => {
    if (timer === undefined) return;
    clearInterval(timer);
    timer = undefined;
    onRelease();
  };
  const press = () => {
    if (timer !== undefined) return;
    onHold();
    timer = setInterval(onHold, EVERY_MS);
  };
  button.addEventListener("pointerdown", (event) => {
    button.setPointerCapture(event.pointerId);
    press();
  });
  for (const end of ["pointerup", "pointercancel", "lostpointercapture", "blur"]) {
    button.addEventListener(end, release);
  }
  button.addEventListener("keydown", (event) => {
    if (event.key === "Enter") press();
  });
  button.addEventListener("keyup", release);
  button.addEventListener("contextmenu", (event) => event.preventDefault());
  // A hidden page gets no events, so it must let go by itself.
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) release();
  });
  return button;
}
