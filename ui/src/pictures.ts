/** Shows each camera's newest picture with the learned links drawn on it. */

import type { CameraInfo, Line, Picture } from "./protocol";

const SKELETON = "#35a7ff";

interface View {
  canvas: HTMLCanvasElement;
  picture: ImageData | null;
}

export class Pictures {
  private views: View[] = [];
  private skeletons: Line[][] = [];

  /** `onClick` gets the place as fractions of the picture's width and height. */
  constructor(
    private readonly container: HTMLElement,
    private readonly onClick: (camera: number, at: [number, number]) => void,
  ) {}

  setCameras(cameras: CameraInfo[]): void {
    const same = cameras.length === this.views.length;
    if (same) return;
    this.views = cameras.map(({ width, height }) => {
      const canvas = document.createElement("canvas");
      canvas.width = width / 2;
      canvas.height = height / 2;
      return { canvas, picture: null };
    });
    this.container.replaceChildren(
      ...this.views.map(({ canvas }, index) => {
        const figure = document.createElement("figure");
        const caption = document.createElement("figcaption");
        caption.textContent = `${cameras[index]!.name} camera`;
        canvas.addEventListener("click", ({ offsetX, offsetY }) => {
          this.onClick(index, [offsetX / canvas.clientWidth, offsetY / canvas.clientHeight]);
        });
        figure.append(canvas, caption);
        return figure;
      }),
    );
  }

  /** Whether a click on a picture moves the arm. */
  setClickable(clickable: boolean): void {
    this.container.classList.toggle("clickable", clickable);
  }

  setSkeletons(skeletons: Line[][]): void {
    this.skeletons = skeletons;
    this.views.forEach((_, camera) => this.draw(camera));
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
    view.picture = image;
    this.draw(camera);
  }

  private draw(camera: number): void {
    const { canvas, picture } = this.views[camera]!;
    const context = canvas.getContext("2d");
    if (!context || !picture) return;
    context.putImageData(picture, 0, 0);
    context.strokeStyle = context.fillStyle = SKELETON;
    context.lineWidth = 3;
    context.lineCap = "round";
    for (const [from, to] of this.skeletons[camera] ?? []) {
      const [ax, ay] = [from[0] * canvas.width, from[1] * canvas.height];
      const [bx, by] = [to[0] * canvas.width, to[1] * canvas.height];
      context.beginPath();
      context.moveTo(ax, ay);
      context.lineTo(bx, by);
      context.stroke();
      context.beginPath();
      context.arc(ax, ay, 4.5, 0, 2 * Math.PI);
      context.fill();
    }
  }
}
