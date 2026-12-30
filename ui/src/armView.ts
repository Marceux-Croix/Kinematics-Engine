/** The 3D view: shows the machine and its goal, and turns joints or moves the tip by
 * dragging. */

import {
  Color,
  DirectionalLight,
  HemisphereLight,
  PerspectiveCamera,
  Quaternion,
  Raycaster,
  Scene,
  Vector2,
  Vector3,
  WebGLRenderer,
} from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { anchorTo } from "./anchor";
import { PAGE } from "./colors";
import { dragJoint, type Grab } from "./drag";
import { frameOf, type Frame } from "./framing";
import { Ghost } from "./ghost";
import { JointMarks } from "./jointMarks";
import { linkPoses } from "./kinematics";
import { MachineMesh } from "./machineMesh";
import type { ArmState, Hello, Mechanism, Preview, Triple } from "./protocol";
import { ShownModel, type Shown } from "./shownModel";
import { SurroundingsMesh } from "./surroundings";
import { TipChoice } from "./tipChoice";
import { TipHandles } from "./tipHandles";
import { upOf } from "./upright";

/** A goal closer than this to the arm is not drawn. */
const GHOST_FROM = 0.02;
/** From where the user first sees the machine. */
const VIEW_FROM = new Vector3(0.6, -0.66, 0.42).normalize();
/** Vertical angle that the 3D camera sees, in degrees. */
const FIELD_OF_VIEW = 32;

/** The callbacks for what the user does in the view. */
interface Listeners {
  /** Called while the user drags a joint, with its new position. */
  drag(joint: number, position: number): void;
  /** Called when a joint is taken hold of (`joint`), and when it is let go (`joint` is null and
   * `before` is the joint that was held). */
  hold(joint: number | null, before: number | null): void;
  /** Called when the user drops the ball of tip `tip` at `place`. */
  tip(place: Triple, tip: number): void;
}

/** The 3D view and all that is in it. */
export class ArmView {
  private readonly renderer = new WebGLRenderer({ antialias: true });
  private readonly scene = new Scene();
  private readonly camera = new PerspectiveCamera(FIELD_OF_VIEW, 1, 0.01, 20);
  private orbit: OrbitControls;
  /** The direction that is up, in the program's frame. */
  private up = new Vector3(0, 0, 1);
  /** Finds what lies under the pointer, by a ray from the viewer. */
  private readonly raycaster = new Raycaster();
  private model: Mechanism | null = null;
  /** Chooses between the learned model and the draft. */
  private readonly shown = new ShownModel();
  private isDraft = false;
  /** The first draft of a learning run. Later drafts are placed where it stands. */
  private firstDraft: Mechanism | null = null;
  /** The floor and boxes from the newest hello message. */
  private surrounding: Pick<Hello, "floor" | "boxes"> = { floor: null, boxes: [] };
  /** The drawn machine, or null without a model. */
  private machine: MachineMesh | null = null;
  /** Center and size of the machine, to place the view and the lights. */
  private frame: Frame | null = null;
  private readonly sun = new DirectionalLight(0xffffff, 2.4);
  /** Whether the view must be fitted to the machine again at the next state report. */
  private mustTurn = false;
  private showsRanges = true;
  private readonly sky = new HemisphereLight(0xffffff, 0xb9bfcc, 2);
  /** The joint positions that are drawn now. */
  private positions: number[] = [];
  /** The joint that the user holds, or null. */
  private grab: Grab | null = null;
  /** The joint positions that the drag asks for. */
  private dragged: number[] = [];
  private busy = false;
  /** Plays planned motions with the ghost. */
  private readonly preview = new Ghost();
  private readonly tips: TipHandles;
  private readonly surroundings = new SurroundingsMesh();
  private readonly marks = new JointMarks();
  /** The joints that are marked. */
  private marked: number[] = [];

  /** `container` is the element that the view fills, `on` receives the user's actions. */
  constructor(
    private readonly container: HTMLElement,
    private readonly on: Listeners,
    choice: TipChoice,
  ) {
    this.tips = new TipHandles(this.scene, choice);
    this.scene.background = new Color(PAGE);
    this.camera.up.set(0, 0, 1);
    this.renderer.shadowMap.enabled = true;
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(1024, 1024);
    this.sun.shadow.radius = 6;
    this.scene.add(this.sky, this.sun, this.sun.target);
    this.scene.add(this.surroundings.group, this.marks.group);

    const canvas = this.renderer.domElement;
    container.prepend(canvas);
    // Capture runs before the orbit control sees the press, so that a press on
    // the arm does not also turn the view.
    canvas.addEventListener("pointerdown", (event) => this.press(event), { capture: true });
    this.orbit = this.orbitAround();
    canvas.addEventListener("pointermove", (event) => this.move(event));
    canvas.addEventListener("pointerup", () => {
      const dropped = this.tips.drop();
      if (dropped) this.on.tip(dropped.place, dropped.tip);
      this.orbit.enabled = true;
      this.release();
    });
    canvas.addEventListener("pointercancel", () => this.release());
    new ResizeObserver(() => this.resize()).observe(container);
  }

  /** The control keeps the direction that is up from the time when it is made. */
  private orbitAround(): OrbitControls {
    this.camera.up.copy(this.up);
    const orbit = new OrbitControls(this.camera, this.renderer.domElement);
    orbit.addEventListener("change", () => this.draw());
    return orbit;
  }

  /** Takes a new model, floor and boxes from the program. */
  hello({ model, floor, boxes }: Hello): void {
    this.surrounding = { floor, boxes };
    // Only a new model may end a drag.
    this.show(this.shown.setLearned(model));
    this.showSurroundings();
    this.placeMarks();
    this.draw();
  }

  /** Shows what the learning understands so far, or ends that with null. It can be looked
   * at, but not taken hold of. */
  draft(model: Mechanism | null): void {
    this.show(this.shown.setDraft(model));
    this.showSurroundings();
    this.draw();
  }

  /** Draws the ground and the boxes again, to fit the present machine. */
  private showSurroundings(): void {
    const { lowest, radius } = this.frame ?? { lowest: 0, radius: 0.3 };
    this.surroundings.show(this.surrounding, this.up, lowest, radius);
  }

  /** Puts the chosen model or draft on screen. */
  private show(change: Shown | null): void {
    if (!change) return;
    this.isDraft = change.isDraft;
    this.firstDraft = change.isDraft ? (change.reframe ? change.model : this.firstDraft) : null;
    if (change.reframe) this.frame = null;
    this.setModel(change.model, !change.isDraft || change.reframe);
  }

  /** Marks these joints, for the form that asks about them. */
  mark(joints: number[]): void {
    if (joints.join() === this.marked.join()) return;
    this.marked = joints;
    this.placeMarks();
    this.draw();
  }

  private placeMarks(): void {
    const model = this.isDraft ? null : this.model;
    this.marks.show(model, this.marked, this.positions, this.frame?.radius ?? 0.3);
  }

  /** Lets the ghost arm play a planned motion. */
  play(preview: Preview): void {
    this.preview.play(preview, performance.now());
  }

  /** Replaces the drawn machine. `mayTurn` allows a new measurement, which can turn the view. */
  private setModel(model: Mechanism | null, mayTurn: boolean): void {
    this.release();
    this.machine?.dispose();
    this.machine = null;
    this.model = model;
    if (!model) this.frame = null;
    if (model) {
      if (mayTurn) this.measure(model);
      const anchor = this.firstDraft && anchorTo(this.firstDraft, model);
      this.machine = new MachineMesh(model, this.frame!.radius, anchor);
      // A model that comes after the last state still stands where its joints are.
      this.machine.place(this.positions);
      this.emphasize(null);
      this.scene.add(this.machine.group);
    }
  }

  /** Whether the user looks at the ranges of all joints here. */
  setShowsRanges(showsRanges: boolean): void {
    this.showsRanges = showsRanges;
    this.emphasize(this.grab?.joint ?? null);
    this.draw();
  }

  /** Makes the range of a joint clear while the user moves it. */
  private emphasize(held: number | null): void {
    this.machine?.rings.emphasize(this.showsRanges && !this.isDraft, held);
  }

  /** A better model of the same machine does not turn the view that the user chose. */
  private measure(model: Mechanism): void {
    const last = this.frame;
    const up = upOf(model);
    this.frame = frameOf(model, up, []);
    this.mustTurn ||= !up.equals(this.up);
    this.up = up;
    this.mustTurn ||= !last || Math.abs(this.frame.radius / last.radius - 1) > 0.5;
  }

  /** The same direction for a machine whose up is another one. */
  private turned(direction: Vector3): Vector3 {
    const turn = new Quaternion().setFromUnitVectors(new Vector3(0, 0, 1), this.up);
    return direction.clone().applyQuaternion(turn);
  }

  /** Fits the view to a new machine, in the pose that it has now. */
  private lookAt(model: Mechanism): void {
    this.mustTurn = false;
    const { center, radius } = frameOf(model, this.up, [], this.positions);
    const far = (radius * 1.1) / Math.tan((FIELD_OF_VIEW * Math.PI) / 360);
    this.camera.near = far / 100;
    this.camera.far = far * 20;
    this.camera.position.copy(center).add(this.turned(VIEW_FROM).multiplyScalar(far));
    this.camera.updateProjectionMatrix();
    this.orbit.dispose();
    this.orbit = this.orbitAround();
    this.orbit.target.copy(center);
    this.orbit.update();
    this.sun.position.copy(center).add(
      this.turned(new Vector3(0.5, -0.7, 2)).multiplyScalar(radius * 1.5),
    );
    this.sun.target.position.copy(center);
    this.sky.position.copy(this.up);
    const { shadow } = this.sun;
    const side = radius * 2;
    Object.assign(shadow.camera, { left: -side, right: side, top: side, bottom: -side });
    Object.assign(shadow.camera, { near: radius * 0.1, far: radius * 8 });
    shadow.camera.updateProjectionMatrix();
  }

  /** Draws the newest state: the machine, the ghost and the balls at the tips. */
  update({ joints, goals, tips, mode, learning, busy, draft }: ArmState): void {
    const present = this.isDraft ? (draft?.joints ?? []) : joints;
    const positions = present.map((position) => position ?? 0);
    this.positions = positions;
    this.busy = busy;
    if (this.model && this.mustTurn) this.lookAt(this.model);
    this.machine?.place(positions);
    if (this.marked.length > 0) this.placeMarks();
    const mayHold = mode === "ready" && learning === null && !busy && !this.isDraft;
    this.tips.follow(mayHold ? tips : []);
    // Only the program can solve the passive joints of a closed loop.
    const wanted = this.grab && !this.model?.loops?.length
      ? this.dragged
      : (this.preview.at(performance.now(), this.busy) ??
        positions.map((position, joint) => goals[joint] ?? position));
    const ghost = this.machine?.ghost;
    if (ghost) {
      ghost.group.visible = wanted.some(
        (goal, joint) => Math.abs(goal - positions[joint]!) > GHOST_FROM,
      );
      ghost.place(wanted);
    }
    this.draw();
  }

  /** Lets go of the machine, for example because the user pressed Stop. */
  release(): void {
    if (this.tips.cancel()) this.orbit.enabled = true;
    if (!this.grab) return;
    const { joint } = this.grab;
    this.grab = null;
    this.orbit.enabled = true;
    this.machine?.arm.highlight(null);
    this.emphasize(null);
    this.on.hold(null, joint);
  }

  /** Takes hold of the ball or the part under the pointer. */
  private press(event: PointerEvent): void {
    this.raycaster.setFromCamera(this.pointer(event), this.camera);
    if (this.tips.grab(this.raycaster, this.camera)) {
      this.orbit.enabled = false;
      this.draw();
      this.renderer.domElement.setPointerCapture(event.pointerId);
      return;
    }
    const hit = this.pick(event);
    if (!hit || !this.model || this.isDraft) return;
    const joint = this.model.joints.findIndex(({ child }) => child === hit.link);
    const held = this.model.joints[joint];
    if (!held || held.kind.value === "fixed" || held.drive === "passive") return;
    this.orbit.enabled = false;
    const pose = linkPoses(this.model, this.positions)[hit.link]!;
    this.grab = { joint, point: hit.point.applyMatrix4(pose.invert()) };
    this.dragged = [...this.positions];
    this.renderer.domElement.setPointerCapture(event.pointerId);
    this.machine?.arm.highlight(hit.link);
    this.emphasize(joint);
    this.on.hold(joint, null);
  }

  /** Drags what is held. With nothing held, shows with the cursor what can be grabbed. */
  private move(event: PointerEvent): void {
    if (this.tips.isHeld) {
      this.raycaster.setFromCamera(this.pointer(event), this.camera);
      this.tips.drag(this.raycaster);
      this.draw();
      return;
    }
    if (!this.grab || !this.model) {
      const free = event.buttons === 0;
      const overArm = () => this.isOnTip(event) || (this.pick(event)?.link ?? 0) > 0;
      const onArm = free && !this.isDraft && overArm();
      this.renderer.domElement.style.cursor = onArm ? "grab" : "";
      return;
    }
    this.renderer.domElement.style.cursor = "grabbing";
    const { joint } = this.grab;
    this.dragged[joint] = dragJoint(
      this.model,
      this.dragged,
      this.grab,
      this.pointer(event),
      this.camera,
    );
    this.on.drag(joint, this.dragged[joint]);
  }

  /** Returns whether the pointer is over a ball at a tip. */
  private isOnTip(event: PointerEvent): boolean {
    this.raycaster.setFromCamera(this.pointer(event), this.camera);
    return this.tips.at(this.raycaster) !== null;
  }

  /** Returns the link of the machine under the pointer and the point that was hit, or null. A link
   * is one rigid part. */
  private pick(event: PointerEvent) {
    const arm = this.machine?.arm;
    if (!arm) return null;
    this.raycaster.setFromCamera(this.pointer(event), this.camera);
    const hit = this.raycaster.intersectObject(arm.group)[0];
    const link = hit ? arm.linkOf(hit.object) : null;
    return hit && link !== null ? { link, point: hit.point } : null;
  }

  /** Returns the pointer place in normalized screen units: -1 to 1, with y upward. */
  private pointer(event: PointerEvent): Vector2 {
    const box = this.renderer.domElement.getBoundingClientRect();
    return new Vector2(
      ((event.clientX - box.left) / box.width) * 2 - 1,
      1 - ((event.clientY - box.top) / box.height) * 2,
    );
  }

  /** Fits the drawing to the size of its element. */
  private resize(): void {
    const { clientWidth, clientHeight } = this.container;
    if (clientWidth === 0 || clientHeight === 0) return;
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.renderer.setSize(clientWidth, clientHeight);
    this.camera.aspect = clientWidth / clientHeight;
    this.camera.updateProjectionMatrix();
    this.draw();
  }

  /** Renders the scene once. Nothing redraws by itself. */
  private draw(): void {
    this.tips.resize(this.camera);
    this.renderer.render(this.scene, this.camera);
  }
}
