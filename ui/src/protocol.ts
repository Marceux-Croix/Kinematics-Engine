/** Messages between the workbench and this window. They mirror the Rust types of the protocol
 * crate. A "frame" here is a coordinate system; a link is one rigid part of the machine. */

import type { HelpCommand, Helps } from "./helpsProtocol";
import type { WeighCommand, Weighing } from "./weighProtocol";

/** A point or direction: x, y and z. */
export type Triple = [number, number, number];

/** A value that the program learned from what it saw, with how sure it is. */
export interface Learned<T> {
  /** The value. It is only a placeholder when `status` is "unknown". */
  value: T;
  /** One standard deviation, in the unit of the value (radians for angles), or null. */
  deviation: number | null;
  /** How far to trust the value. */
  status: "unknown" | "estimated" | "verified";
  /** Why the value is unknown or uncertain, in words for the user. */
  reason?: string;
}

/** A place and a turn. */
export interface Pose {
  /** The turn as a quaternion (a 4-number form of a rotation) in the order x, y, z, w. */
  rotation: [number, number, number, number];
  /** The shift, in units of the model. */
  translation: Triple;
}

/** The connection of two links, which lets one move against the other. */
export interface Joint {
  name: string;
  /** Number of the link that carries the joint. */
  parent: number;
  /** Number of the link that the joint moves. */
  child: number;
  /** Whether the joint turns, slides or does not move. */
  kind: Learned<"rotating" | "sliding" | "fixed">;
  /** Pose of the child in the parent at joint position zero. */
  origin: Learned<Pose>;
  /** The line that the joint turns about or slides along: a direction of length 1 in the child. */
  axis: Learned<Triple>;
  /** Lowest and highest joint position: radians for a turning joint, units of length for a
   * sliding one. */
  range: Learned<[number, number]>;
  /** A passive joint has no motor; a closed loop moves it. */
  drive?: "active" | "passive";
}

/** The solid shape of one part: a closed surface in the frame and unit of its link. */
export interface Body {
  corners: Triple[];
  /** Three corner numbers each, counterclockwise when seen from outside. */
  triangles: [number, number, number][];
  /** For each triangle, whether a camera saw past the part there. Where false, the real part
   * can be smaller. */
  seen: boolean[];
  /** Bars with round ends around the surface: two ends and a radius. Not drawn. */
  capsules: [Triple, Triple, number][];
}

/** The model of a machine: its links and the joints between them. */
export interface Mechanism {
  /** The rigid parts. The first is the base. */
  links: {
    name: string;
    /** The bar of the part: two ends and a radius. */
    shape: [Triple, Triple, number][];
    /** The followed points of the part, in its own frame. */
    points?: Learned<Triple>[];
    /** Absent when no shape was learned. */
    body?: Body;
  }[];
  /** The joints. Positions lists use the same order. */
  joints: Joint[];
  /** Links that must meet. A robot file (URDF) cannot describe them. */
  loops?: LoopClosure[];
  /** The motors, by their address (the name that the device layer gives a motor). */
  actuators?: { address: string }[];
  /** How far each motor moves each joint: `ratio` joint units per unit of the motor. */
  actuation?: { terms: { motor: string; joint: number; ratio: number }[] };
  /** What is not known about a motor, by its address. */
  motor_notes?: Record<string, string>;
  /** Millimeters in one unit of length of the model, set after the user measures one distance. */
  millimeters_per_unit?: Learned<number> | null;
  /** Where the cameras stand, in the frame of the first link. */
  cameras?: { pose: Learned<Pose> }[];
  /** The joint that opens and closes the gripper, with its two positions. */
  gripper?: { joint: number; open: number; closed: number } | null;
}

/** A pin that joins two links and closes a loop, at a pose in each of them. */
export interface LoopClosure {
  link_a: number;
  pose_a: Pose;
  link_b: number;
  pose_b: Pose;
  /** Whether the two links can turn about the pin. */
  hinged: boolean;
}

/** A camera and the size of its pictures in pixels. */
export interface CameraInfo {
  name: string;
  width: number;
  height: number;
}

/** Two opposite corners. */
export type Box = [Triple, Triple];

/** What one step of a sequence does. */
export type Action =
  | { do: "pose"; motors: Record<string, number> }
  | { do: "tip"; place: Triple }
  | { do: "tips"; targets: { tip: number; place: Triple }[] }
  | { do: "path"; motors: string[]; points: number[][]; seconds: number }
  | { do: "gripper"; open: boolean }
  | { do: "wait"; seconds: number }
  | { do: "repeat"; last: number; times: number };

/** One step of a sequence, with its name. */
export type Step = { name: string } & Action;

/** A motion that the user builds, step by step. */
export interface Sequence {
  name: string;
  /** Fingerprint of the model that the sequence was made with. */
  model: string;
  steps: Step[];
}

/** The part of the program that a plugin replaces: the file export, the choice of poses while
 * learning, or the following of points in pictures. */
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

/** What the window knows about one installed plugin. */
export interface PluginInfo {
  name: string;
  version: string;
  /** Null when the plugin's own description has a mistake. */
  kind: PluginKind | null;
  /** Whether the program uses this plugin now. */
  active: boolean;
  controls: PluginControl[];
  /** What is wrong with the plugin, or null. */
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

/** Sent at the start and each time something in it changes. */
export interface Hello {
  type: "hello";
  /** The model of the machine, or null before there is one. */
  model: Mechanism | null;
  /** Whether the program learned the model by itself. */
  learned: boolean;
  simulated: boolean;
  /** The cameras that were found. */
  cameras: CameraInfo[];
  /** Distances between joint axes that the user can measure on the arm. */
  measurable: { joints: [number, number]; distance: number }[];
  /** The boxes that the machine must not touch. */
  boxes: Box[];
  /** Height below which the arm has never been. */
  floor: number | null;
  /** The sequence that is open. */
  sequence: Sequence;
  /** Names of the saved sequences. */
  saved: string[];
  /** The installed plugins. */
  plugins: PluginInfo[];
  /** Outputs of the machine besides motors. */
  outputs: Channel[];
  /** Inputs of the machine besides cameras. */
  inputs: Channel[];
  /** The step that is not possible, with the reason. */
  problem: [number, string] | null;
  /** The optional helps for joints that stay unknown. */
  helps: Helps;
  /** The weights of the parts, or null before a weighing. */
  weighing?: Weighing | null;
}

/** What a motor reports by itself. */
export interface Motor {
  id: string;
  position?: number | null;
  temperature_celsius?: number | null;
}

/** The two ends of a line on a picture, each as x and y in fractions of the picture's size. */
export type Line = [[number, number], [number, number]];

/** A job that moves the machine on its own. */
export type Job =
  | { kind: "learning" | "touch_table" }
  | { kind: "look_at_joint"; joint: number }
  /** `ask` is null, or the program waits for a person to put the known weight on (true) or
   * to take it off (false). */
  | { kind: "weigh_parts"; joint: number | null; ask: boolean | null };

/** The present state of the machine, sent again and again. */
export interface ArmState {
  type: "state";
  /** Measured joint positions. Null for a joint that no motor reports. */
  joints: (number | null)[];
  /** Where each joint was last told to go. */
  goals: (number | null)[];
  /** Place of the tip (the free end of the machine) in the frame of the first link. */
  tip: Triple | null;
  /** Every tip, with where each camera sees it. */
  tips: TipMark[];
  /** Every motor that was found. */
  motors: Motor[];
  /** Locked until the user confirms that the area is clear; guiding while a hand leads the
   * machine. */
  mode: "locked" | "ready" | "guiding" | "stopped";
  /** The job that runs, or null. */
  job: Job | null;
  /** Share of the job that is done, while the arm learns, looks again or touches the table. */
  learning: number | null;
  /** The motion that runs now. `step` is null for a single move. */
  running: { step: number | null; paused: boolean } | null;
  /** Whether the machine moves or is about to move because somebody asked. */
  busy: boolean;
  /** Cameras that were moved. */
  bumped: number[];
  /** What the user should know, or null. */
  notice: string | null;
  /** Why the machine cannot be driven until its start position is checked. Absent when the
   * positions of all motors are sure. */
  start_check?: StartCheck;
  /** For each camera, the learned links in fractions of the picture. */
  skeletons: Line[][];
  /** The pose of the draft, while there is one. */
  draft: DraftPose | null;
  /** What each output is set to. */
  outputs: { id: string; value: number }[];
  /** What each input reads now. Null when a sensor gives no value. */
  readings: { id: string; value: number | null }[];
}

/** The positions of motors that only count their steps are not sure. */
export interface StartCheck {
  /** The reason and what helps, in words for the user. */
  why: string;
  /** Whether the command "check_start" can help. */
  can_look: boolean;
  /** Whether that command moves the machine. */
  moves: boolean;
  /** Whether the program looks at the pictures now. */
  looks: boolean;
}

/** One link of the draft as a line on a picture. */
export interface DraftLine {
  ends: Line;
  /** Whether the joint that moves this link is known. */
  known: boolean;
}

/** The draft at the present motor positions. */
export interface DraftPose {
  /** Joint positions of the draft. Null for a joint that no motor reports. */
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

/** One tip of the machine. */
export interface TipMark {
  /** In the frame of the first link. */
  place: Triple;
  /** Where each camera sees it, in fractions of the picture. Null when a camera does not. */
  seen: ([number, number] | null)[];
}

/** A planned motion for the ghost arm. */
export interface Preview {
  type: "preview";
  poses: number[][];
  seconds: number;
}

/** The program did not accept the last command. */
export interface Refused {
  type: "refused";
  reason: string;
}

/** What the window can ask the program to do. Joints are numbered from zero; places are in the
 * frame of the first link. A "jog" command moves only while it is sent again and again. */
export type Command =
  | HelpCommand
  | WeighCommand
  | { type: "area_is_clear" | "stop" | "learn" | "look_again" | "end_jog" }
  | { type: "check_start" }
  | { type: "stands_at_start"; it_stands_there: boolean }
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

/** Sends one command to the program. */
export type Send = (command: Command) => void;

/** One camera picture, with three bytes (red, green, blue) for each pixel. */
export interface Picture {
  camera: number;
  width: number;
  height: number;
  rgb: Uint8Array;
}

/** Reads a binary message as a picture: camera number, width and height as big-endian 16-bit
 * numbers, then the pixels. */
export function unpackPicture(data: ArrayBuffer): Picture {
  const head = new DataView(data);
  return {
    camera: head.getUint16(0),
    width: head.getUint16(2),
    height: head.getUint16(4),
    rgb: new Uint8Array(data, 6),
  };
}
