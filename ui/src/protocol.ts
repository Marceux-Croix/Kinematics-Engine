/** Messages between the workbench and this window. */

export type Triple = [number, number, number];

export interface Learned<T> {
  value: T;
  deviation: number | null;
  status: "unknown" | "estimated" | "verified";
}

export interface Pose {
  rotation: [number, number, number, number];
  translation: Triple;
}

export interface Joint {
  name: string;
  parent: number;
  child: number;
  kind: Learned<"rotating" | "sliding" | "fixed">;
  origin: Learned<Pose>;
  axis: Learned<Triple>;
  range: Learned<[number, number]>;
}

export interface Mechanism {
  links: { name: string; shape: [Triple, Triple, number][] }[];
  joints: Joint[];
}

export interface CameraInfo {
  name: string;
  width: number;
  height: number;
}

export interface Hello {
  type: "hello";
  model: Mechanism | null;
  /** Whether the program learned the model by itself. */
  learned: boolean;
  cameras: CameraInfo[];
}

export type Line = [[number, number], [number, number]];

export interface ArmState {
  type: "state";
  joints: (number | null)[];
  goals: (number | null)[];
  mode: "locked" | "ready" | "stopped";
  /** Share of the learning that is done, while the arm learns. */
  learning: number | null;
  notice: string | null;
  /** For each camera, the learned links in fractions of the picture. */
  skeletons: Line[][];
}

export type Command =
  | { type: "set_joint"; joint: number; position: number }
  | { type: "click"; camera: number; at: [number, number] }
  | { type: "learn" }
  | { type: "stop" }
  | { type: "area_is_clear" };

export interface Picture {
  camera: number;
  width: number;
  height: number;
  rgb: Uint8Array;
}

/** Camera number, width and height as big-endian 16-bit numbers, then pixels. */
export function unpackPicture(data: ArrayBuffer): Picture {
  const head = new DataView(data);
  return {
    camera: head.getUint16(0),
    width: head.getUint16(2),
    height: head.getUint16(4),
    rgb: new Uint8Array(data, 6),
  };
}
