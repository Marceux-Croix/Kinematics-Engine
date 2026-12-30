/** Shows each camera's newest picture with the learned links drawn on it. */

import { ON_PICTURE, ON_PICTURE_EDGE } from "./colors";
import { drawLinks } from "./linkLines";
import { make } from "./elements";
import type { CameraInfo, DraftLine, Line, Picture, TipMark } from "./protocol";
import { ballAt, type TipChoice } from "./tipChoice";
import { DRAFT_LABEL } from "./words";

/** The elements and data of one camera's picture. */
interface View {
  element: HTMLElement;
  /** The canvas on screen, at the camera's own size. */
  canvas: HTMLCanvasElement;
  caption: HTMLElement;
  name: string;
  /** The picture in its own size, which can be smaller than the camera's. */
  picture: HTMLCanvasElement | null;
}

/** The camera pictures with their lines and tip balls. A click on a picture moves the machine. */
export class Pictures {
  private views: View[] = [];
  /** The camera list as text, to notice a change. */
  private shown = "";
  /** For each camera, the learned links as lines in fractions of the picture. */
  private skeletons: Line[][] = [];
  /** Each tip and where each camera sees it. */
  private tips: TipMark[] = [];
  /** The lines of the draft for each camera, while there is one. */
  private draft: DraftLine[][] | null = null;
  private isClickable = false;

  /** `onClick` gets the place as fractions of the picture's width and height. */
  constructor(
    private readonly onClick: (camera: number, at: [number, number]) => void,
    private readonly choice: TipChoice,
  ) {}

  /** Makes one picture element per camera. Returns the new elements, or null when the cameras
   * are the same as before. */
  setCameras(cameras: CameraInfo[]): HTMLElement[] | null {
    const text = JSON.stringify(cameras);
    if (text === this.shown) return null;
    this.shown = text;
    this.views = cameras.map(({ name, width, height }, index) => {
      const canvas = make("canvas", { width, height });
      // A press on a ball chooses its tip. A release elsewhere moves the tip there.
      let isDown = false;
      let pressed: number | null = null;
      const place = ({ offsetX, offsetY }: PointerEvent): [number, number] => [
        offsetX / canvas.clientWidth,
        offsetY / canvas.clientHeight,
      ];
      const ball = (at: [number, number]) =>
        ballAt(this.tips, index, at, [canvas.clientWidth, canvas.clientHeight]);
      canvas.addEventListener("pointerdown", (event) => {
        isDown = this.isClickable && event.button === 0;
        if (!isDown) return;
        pressed = ball(place(event));
        if (pressed !== null) this.choice.choose(pressed);
        canvas.setPointerCapture(event.pointerId);
      });
      canvas.addEventListener("pointerup", (event) => {
        if (!isDown) return;
        isDown = false;
        const at = place(event);
        const stayed = pressed !== null && ball(at) === pressed;
        pressed = null;
        if (this.isClickable && !stayed) this.onClick(index, at);
      });
      canvas.addEventListener("pointercancel", () => {
        isDown = false;
        pressed = null;
      });
      const caption = make("figcaption", {}, `${name} camera`);
      const element = make(
        "figure",
        { className: "view picture is-waiting", ariaLabel: `${name} camera` },
        make("span", { className: "waiting" }, `Waiting for the ${name} camera`),
        make("div", { className: "sheet" }, canvas, caption),
      );
      element.style.setProperty("--ratio", String(width / height));
      return { element, canvas, caption, name, picture: null };
    });
    return this.views.map(({ element }) => element);
  }

  /** Whether a click on a picture moves the machine. */
  setClickable(isClickable: boolean): void {
    this.isClickable = isClickable;
    this.views.forEach(({ element }) => element.classList.toggle("clickable", isClickable));
  }

  /** Takes the newest lines of the learned links and draws every picture again. */
  setSkeletons(skeletons: Line[][]): void {
    this.skeletons = skeletons;
    this.views.forEach((view, camera) => this.draw(view, camera));
  }

  /** The draft of a learning run takes the place of the model's lines. Null ends it. */
  setDraft(draft: DraftLine[][] | null): void {
    if (!draft && !this.draft) return;
    this.draft = draft;
    this.views.forEach((view, camera) => {
      const label = draft ? `: ${DRAFT_LABEL.toLowerCase()}` : "";
      view.caption.textContent = `${view.name} camera${label}`;
      this.draw(view, camera);
    });
  }

  /** Takes the newest places of the tips. The next drawing shows them. */
  setTips(tips: TipMark[]): void {
    this.tips = tips;
  }

  /** Shows a new picture from a camera. `rgb` has three bytes per pixel, row by row. */
  show({ camera, width, height, rgb }: Picture): void {
    const view = this.views[camera];
    if (!view) return;
    const image = new ImageData(width, height);
    for (let from = 0, to = 0; from < rgb.length; from += 3, to += 4) {
      image.data[to] = rgb[from]!;
      image.data[to + 1] = rgb[from + 1]!;
      image.data[to + 2] = rgb[from + 2]!;
      image.data[to + 3] = 255;
    }
    view.picture ??= make("canvas");
    if (view.picture.width !== width) view.picture.width = width;
    if (view.picture.height !== height) view.picture.height = height;
    view.picture.getContext("2d")?.putImageData(image, 0, 0);
    view.element.classList.remove("is-waiting");
    this.draw(view, camera);
  }

  /** Draws one view: the picture, then the lines, then the balls when clicks are possible. */
  private draw({ canvas, picture }: View, camera: number): void {
    const context = canvas.getContext("2d");
    if (!context || !picture) return;
    context.drawImage(picture, 0, 0, canvas.width, canvas.height);
    const learned = (this.skeletons[camera] ?? []).map((ends) => ({ ends, known: true }));
    drawLinks(context, canvas, this.draft ? (this.draft[camera] ?? []) : learned);
    if (this.isClickable) this.drawBalls(context, canvas, camera, canvas.width / 200);
  }

  /** Draws a ball at each tip that this camera sees; the chosen tip is filled. `width` is the
   * measure for sizes on the canvas, in pixels. */
  private drawBalls(
    context: CanvasRenderingContext2D,
    canvas: HTMLCanvasElement,
    camera: number,
    width: number,
  ): void {
    this.tips.forEach(({ seen }, tip) => {
      const at = seen[camera];
      if (!at) return;
      const isChosen = this.choice.of(this.tips.length) === tip;
      context.beginPath();
      context.arc(at[0] * canvas.width, at[1] * canvas.height, width * 2.6, 0, 2 * Math.PI);
      context.fillStyle = isChosen ? ON_PICTURE : ON_PICTURE_EDGE;
      context.strokeStyle = isChosen ? "#fff" : ON_PICTURE;
      context.lineWidth = width * 0.8;
      context.fill();
      context.stroke();
    });
  }
}
