/** Places the views: one is large, and the others are in the strip below it. The
 * pictures have the large place until the machine knows itself. Then the learned
 * model takes it. The user can enlarge another view at any time. */

import { button, make } from "./elements";
import { icon } from "./icons";
import { DRAFT_LABEL } from "./words";

export type View = "model" | number;

/** The views to show, with the large one first. */
export function arrange(
  cameras: number,
  hasModel: boolean,
  chosen: View | null,
  hasDraft = false,
): View[] {
  const views: View[] = [...(hasModel ? (["model"] as const) : []), ...Array(cameras).keys()];
  // Before the machine is learned, a draft stands beside the pictures, not over them.
  if (hasDraft && !hasModel) views.push("model");
  if (chosen === null || !views.includes(chosen)) return views;
  return [chosen, ...views.filter((view) => view !== chosen)];
}

export class Stage {
  private cameras: HTMLElement[] = [];
  private hasModel: boolean | null = null;
  private chosen: View | null = null;
  private hasDraft = false;
  private readonly empty = make(
    "div",
    { className: "view no-camera is-main", hidden: true },
    "No camera was found. Connect a webcam, then start the workbench program again.",
  );

  constructor(
    private readonly container: HTMLElement,
    private readonly model: HTMLElement,
    private readonly motors: HTMLElement,
  ) {
    container.append(this.empty, model, motors);
    model.append(this.enlarge("model", "the learned model"));
  }

  setCameras(pictures: HTMLElement[]): void {
    this.cameras.forEach((picture) => picture.remove());
    this.cameras = pictures;
    pictures.forEach((picture, camera) => {
      picture.append(this.enlarge(camera, picture.ariaLabel ?? "this picture"));
      this.container.insertBefore(picture, this.motors);
    });
    this.place();
  }

  setModel(hasModel: boolean): void {
    if (hasModel === this.hasModel) return;
    this.hasModel = hasModel;
    this.chosen = null;
    this.place();
  }

  setDraft(hasDraft: boolean): void {
    this.model.classList.toggle("is-draft", hasDraft);
    const caption = this.model.querySelector("figcaption");
    if (caption) caption.textContent = hasDraft ? DRAFT_LABEL : "Learned model";
    if (hasDraft === this.hasDraft) return;
    this.hasDraft = hasDraft;
    this.place();
  }

  private enlarge(view: View, what: string): HTMLButtonElement {
    const enlarge = button("", () => {
      this.chosen = view;
      this.place();
    }, "btn square enlarge");
    enlarge.ariaLabel = enlarge.title = `Enlarge ${what}`;
    enlarge.append(icon("enlarge"));
    return enlarge;
  }

  private place(): void {
    const order = arrange(
      this.cameras.length,
      this.hasModel ?? false,
      this.chosen,
      this.hasDraft,
    );
    const [main] = order;
    this.model.hidden = !this.hasModel && !this.hasDraft;
    this.empty.hidden = main !== undefined;
    this.empty.classList.toggle("is-main", main === undefined);
    this.model.classList.toggle("is-main", main === "model");
    this.cameras.forEach((picture, camera) => picture.classList.toggle("is-main", camera === main));
    this.container.classList.toggle("is-pictures", main !== "model");
    this.container.style.setProperty("--count", String(Math.max(order.length - 1, 0)));
    this.container.classList.toggle("has-one", order.length <= 1);
  }
}
