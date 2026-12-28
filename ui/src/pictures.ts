/** Shows the newest picture from each camera. */

import type { CameraInfo, Picture } from "./protocol";

export class Pictures {
  private canvases: HTMLCanvasElement[] = [];

  constructor(private readonly container: HTMLElement) {}

  setCameras(cameras: CameraInfo[]): void {
    this.canvases = cameras.map(({ width, height }) => {
      const canvas = document.createElement("canvas");
      canvas.width = width;
      canvas.height = height;
      return canvas;
    });
    this.container.replaceChildren(
      ...this.canvases.map((canvas, index) => {
        const figure = document.createElement("figure");
        const caption = document.createElement("figcaption");
        caption.textContent = `${cameras[index]!.name} camera`;
        figure.append(canvas, caption);
        return figure;
      }),
    );
  }

  show({ camera, width, height, rgb }: Picture): void {
    const context = this.canvases[camera]?.getContext("2d");
    if (!context) return;
    const image = context.createImageData(width, height);
    for (let from = 0, to = 0; from < rgb.length; from += 3, to += 4) {
      image.data[to] = rgb[from]!;
      image.data[to + 1] = rgb[from + 1]!;
      image.data[to + 2] = rgb[from + 2]!;
      image.data[to + 3] = 255;
    }
    context.putImageData(image, 0, 0);
  }
}
