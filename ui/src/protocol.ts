/** Messages between the workbench and this window. */

export type Triple = [number, number, number];

export interface Learned<T> {
  value: T;
  deviation: number | null;
  status: "unknown" | "estimated" | "verified";
  reason?: string;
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
  /** A passive joint has no motor; a closed loop moves it. */
  drive?: "active" | "passive";
}

export interface Mechanism {
  links: {
    name: string;
    /** The bar of the part: two ends and a radius. */
    shape: [Triple, Triple, number][];
    /** The followed points of the part, in its own frame. */
    points?: Learned<Triple>[];
  }[];
  joints: Joint[];
  /** Links that must meet. A robot file (URDF) cannot describe them. */
  loops?: LoopClosure[];
  actuators?: { address: string }[];
  actuation?: { terms: { motor: string; joint: number; ratio: number }[] };
  /** What is not known about a motor, by its address. */
  motor_notes?: Record<string, string>;
  millimeters_per_unit?: Learned<number> | null;
  /** Where the cameras stand, in the frame of the first link. */
  cameras?: { pose: Learned<Pose> }[];
  gripper?: { joint: number; open: number; closed: number } | null;
}

/** A pin that joins two links and closes a loop, at a pose in each of them. */
export interface LoopClosure {
  link_a: number;
  pose_a: Pose;
  link_b: number;
  pose_b: Pose;
  hinged: boolean;
}

export interface CameraInfo {
  name: string;
  width: number;
  height: number;
}

/** Two opposite corners. */
export type Box = [Triple, Triple];

export type Action =
  | { do: "pose"; motors: Record<string, number> }
  | { do: "tip"; place: Triple }
  | { do: "tips"; targets: { tip: number; place: Triple }[] }
  | { do: "path"; motors: string[]; points: number[][]; seconds: number }
  | { do: "gripper"; open: boolean }
  | { do: "wait"; seconds: number }
  | { do: "repeat"; last: number; times: number };

export type Step = { name: string } & Action;

export interface Sequence {
  name: string;
  model: string;
  steps: Step[];
}

export type PluginKind = "exporter" | "explorer" | "tracker";

/** A control that a plugin declares. A switch is 0 or 1. */
export interface PluginControl {
  name: string;
  label: string;
  shape: "slider" | "switch";
  min?: number;
  max?: number;
  value: number;
}

export interface PluginInfo {
  name: string;
  version: string;
  /** Null when the plugin's own description has a mistake. */
  kind: PluginKind | null;
  active: boolean;
  controls: PluginControl[];
  problem: string | null;
}

/** An output or input that the machine has besides motors and cameras. */
export interface Channel {
  id: string;
  /** What it acts on or measures, in the words of the device. */
  quantity: string;
  unit: string;
  range: [number, number];
}

export interface Hello {
  type: "hello";
  model: Mechanism | null;
  /** Whether the program learned the model by itself. */
  learned: boolean;
  simulated: boolean;
  cameras: CameraInfo[];
  /** Distances between joint axes that the user can measure on the arm. */
  measurable: { joints: [number, number]; distance: number }[];
  boxes: Box[];
  /** Height below which the arm has never been. */
  floor: number | null;
  sequence: Sequence;
  saved: string[];
  plugins: PluginInfo[];
  outputs: Channel[];
  inputs: Channel[];
  /** The step that is not possible, with the reason. */
  problem: [number, string] | null;
}

/** What a motor reports by itself. */
export interface Motor {
  id: string;
  position?: number | null;
  temperature_celsius?: number | null;
}

export type Line = [[number, number], [number, number]];

export interface ArmState {
  type: "state";
  joints: (number | null)[];
  goals: (number | null)[];
  tip: Triple | null;
  /** Every tip, with where each camera sees it. */
  tips: TipMark[];
  motors: Motor[];
  mode: "locked" | "ready" | "guiding" | "stopped";
  /** Share of the learning that is done, while the arm learns. */
  learning: number | null;
  running: { step: number | null; paused: boolean } | null;
  busy: boolean;
  /** Cameras that were moved. */
  bumped: number[];
  notice: string | null;
  /** For each camera, the learned links in fractions of the picture. */
  skeletons: Line[][];
  /** The pose of the draft, while there is one. */
  draft: DraftPose | null;
  /** What each output is set to. */
  outputs: { id: string; value: number }[];
  readings: { id: string; value: number | null }[];
}

export interface DraftLine {
  ends: Line;
  /** Whether the joint that moves this link is known. */
  known: boolean;
}

export interface DraftPose {
  joints: (number | null)[];
  skeletons: DraftLine[][];
}

/** What the program understands while it still learns. It is for the eye only and never
 * the model. */
export interface Draft {
  type: "draft";
  /** Null ends the display of the draft. */
  model: Mechanism | null;
}

export interface TipMark {
  place: Triple;
  seen: ([number, number] | null)[];
}

/** A planned motion for the ghost arm. */
export interface Preview {
  type: "preview";
  poses: number[][];
  seconds: number;
}

export interface Refused {
  type: "refused";
  reason: string;
}

export type Command =
  | { type: "area_is_clear" | "stop" | "learn" | "look_again" | "end_jog" }
  | { type: "save_sequence" | "check_sequence" | "guide" | "end_guide" }
  | { type: "set_joint"; joint: number; position: number }
  | { type: "click"; camera: number; at: [number, number]; tip?: number }
  | { type: "move_tip"; place: Triple; tip?: number }
  | { type: "jog_joint"; joint: number; speed: number }
  | { type: "jog_tip"; direction: Triple; tip?: number }
  | { type: "gripper"; open: boolean }
  | { type: "set_output"; output: string; value: number }
  | { type: "set_gripper"; joint: number | null; open: number; closed: number }
  | { type: "set_length"; joints: [number, number]; millimeters: number }
  | { type: "set_boxes"; boxes: Box[] }
  | { type: "add_step"; name: string | null; tip: boolean }
  | { type: "set_sequence"; sequence: Sequence }
  | { type: "open_sequence"; name: string }
  | { type: "run_sequence"; area_is_clear: boolean }
  | { type: "pause"; paused: boolean }
  | { type: "use_plugin"; kind: PluginKind; name: string | null }
  | { type: "swap_plugin"; kind: PluginKind }
  | { type: "set_control"; kind: PluginKind; control: string; value: number }
  | { type: "simulated_hand"; joint: number; position: number | null };

export type Send = (command: Command) => void;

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
