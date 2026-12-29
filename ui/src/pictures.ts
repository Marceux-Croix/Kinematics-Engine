/** Shows each camera's newest picture with the learned links drawn on it. */

import { ON_PICTURE, ON_PICTURE_EDGE } from "./colors";
import { make } from "./elements";
import type { CameraInfo, Line, Picture, TipMark } from "./protocol";
import { ballAt, type TipChoice } from "./tipChoice";

interface View {
  element: HTMLElement;
  canvas: HTMLCanvasElement;
  /** The picture in its own size, which can be smaller than the camera's. */
  picture: HTMLCanvasElement | null;
}

export class Pictures {
  private views: View[] = [];
  private shown = "";
  private skeletons: Line[][] = [];
  private tips: TipMark[] = [];
  private isClickable = false;

  /** `onClick` gets the place as fractions of the picture's width and height. */
  constructor(
    private readonly onClick: (camera: number, at: [number, number]) => void,
    private readonly choice: TipChoice,
  ) {}

  /** Returns the new elements, or null when the cameras are the same as before. */
  setCameras(cameras: CameraInfo[]): HTMLElement[] | null {
    const text = JSON.stringify(cameras);
    if (text === this.shown) return null;
    this.shown = text;
    this.views = cameras.map(({ name, width, height }, index) => {
      const canvas = make("canvas", { width, height });
      // A press on a ball chooses its tip. Let go elsewhere, it moves there.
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
      const element = make(
        "figure",
        { className: "view picture is-waiting", ariaLabel: `${name} camera` },
        make("span", { className: "waiting" }, `Waiting for the ${name} camera`),
        make("div", { className: "sheet" }, canvas, make("figcaption", {}, `${name} camera`)),
      );
      element.style.setProperty("--ratio", String(width / height));
      return { element, canvas, picture: null };
    });
    return this.views.map(({ element }) => element);
  }

  /** Whether a click on a picture moves the machine. */
  setClickable(isClickable: boolean): void {
    this.isClickable = isClickable;
    this.views.forEach(({ element }) => element.classList.toggle("clickable", isClickable));
  }

  setSkeletons(skeletons: Line[][]): void {
    this.skeletons = skeletons;
    this.views.forEach((view, camera) => this.draw(view, camera));
  }

  setTips(tips: TipMark[]): void {
    this.tips = tips;
  }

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

  private draw({ canvas, picture }: View, camera: number): void {
    const context = canvas.getContext("2d");
    if (!context || !picture) return;
    context.drawImage(picture, 0, 0, canvas.width, canvas.height);
    const lines = (this.skeletons[camera] ?? []).map((line) =>
      line.map(([x, y]) => [x * canvas.width, y * canvas.height] as const),
    );
    // The line keeps its width in relation to the picture.
    const width = canvas.width / 200;
    context.lineCap = "round";
    for (const [color, more] of [[ON_PICTURE_EDGE, width], [ON_PICTURE, 0]] as const) {
      context.strokeStyle = context.fillStyle = color;
      context.lineWidth = width + more;
      context.beginPath();
      for (const [from, to] of lines) {
        context.moveTo(...from!);
        context.lineTo(...to!);
      }
      context.stroke();
      for (const [from] of lines) {
        context.beginPath();
        context.arc(...from!, width * 1.6 + more / 2, 0, 2 * Math.PI);
        context.fill();
      }
    }
    context.fillStyle = "#fff";
    for (const [from] of lines) {
      context.beginPath();
      context.arc(...from!, width * 0.8, 0, 2 * Math.PI);
      context.fill();
    }
    if (this.isClickable) this.drawBalls(context, canvas, camera, width);
  }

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
