/** The 3D view: shows the arm and its goal, and turns joints by dragging. */

import {
  Color,
  DirectionalLight,
  GridHelper,
  HemisphereLight,
  PerspectiveCamera,
  Raycaster,
  Scene,
  Vector2,
  WebGLRenderer,
} from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { ArmMesh } from "./armMesh";
import { dragJoint, type Grab } from "./drag";
import { linkPoses } from "./kinematics";
import type { Mechanism } from "./protocol";

/** A goal closer than this to the arm is not drawn. */
const GHOST_FROM = 0.02;

export class ArmView {
  private readonly renderer = new WebGLRenderer({ antialias: true });
  private readonly scene = new Scene();
  private readonly camera = new PerspectiveCamera(40, 1, 0.01, 20);
  private readonly orbit: OrbitControls;
  private readonly raycaster = new Raycaster();
  private model: Mechanism | null = null;
  private arm: ArmMesh | null = null;
  private ghost: ArmMesh | null = null;
  private positions: number[] = [];
  private grab: Grab | null = null;
  private dragged: number[] = [];

  constructor(
    private readonly container: HTMLElement,
    private readonly onDrag: (joint: number, position: number) => void,
    private readonly onHold: (joint: number | null) => void,
  ) {
    this.scene.background = new Color(0xeceef0);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(0.75, -0.8, 0.55);
    const sun = new DirectionalLight(0xffffff, 2.2);
    sun.position.set(1, -1.5, 2.5);
    const grid = new GridHelper(1.2, 12, 0xaab2b8, 0xd3d8dc);
    grid.rotation.x = Math.PI / 2;
    this.scene.add(new HemisphereLight(0xffffff, 0x9aa3a9, 1.6), sun, grid);

    const canvas = this.renderer.domElement;
    container.prepend(canvas);
    this.orbit = new OrbitControls(this.camera, canvas);
    this.orbit.target.set(0, 0, 0.2);
    this.orbit.update();
    this.orbit.addEventListener("change", () => this.draw());

    // Capture runs before the orbit control sees the press, so that a press on
    // the arm does not also turn the view.
    canvas.addEventListener("pointerdown", (event) => this.press(event), { capture: true });
    canvas.addEventListener("pointermove", (event) => this.move(event));
    for (const end of ["pointerup", "pointercancel"] as const) {
      canvas.addEventListener(end, () => this.release());
    }
    new ResizeObserver(() => this.resize()).observe(container);
  }

  setModel(model: Mechanism | null): void {
    this.release();
    this.arm?.dispose();
    this.ghost?.dispose();
    this.arm = this.ghost = null;
    this.model = model;
    if (model) {
      this.arm = new ArmMesh(model, false);
      this.ghost = new ArmMesh(model, true);
      this.scene.add(this.arm.group, this.ghost.group);
    }
    this.draw();
  }

  update(positions: number[], goals: (number | null)[]): void {
    this.positions = positions;
    this.arm?.place(positions);
    const wanted = this.grab
      ? this.dragged
      : positions.map((position, joint) => goals[joint] ?? position);
    if (this.ghost) {
      this.ghost.group.visible = wanted.some(
        (goal, joint) => Math.abs(goal - positions[joint]!) > GHOST_FROM,
      );
      this.ghost.place(wanted);
    }
    this.draw();
  }

  /** Lets go of the arm, for example because the user pressed Stop. */
  release(): void {
    if (!this.grab) return;
    this.grab = null;
    this.orbit.enabled = true;
    this.arm?.highlight(null);
    this.onHold(null);
  }

  private press(event: PointerEvent): void {
    const hit = this.pick(event);
    if (!hit || !this.model) return;
    const joint = this.model.joints.findIndex(({ child }) => child === hit.link);
    if (joint < 0 || this.model.joints[joint]!.kind.value === "fixed") return;
    this.orbit.enabled = false;
    const pose = linkPoses(this.model, this.positions)[hit.link]!;
    this.grab = { joint, point: hit.point.applyMatrix4(pose.invert()) };
    this.dragged = [...this.positions];
    this.renderer.domElement.setPointerCapture(event.pointerId);
    this.arm?.highlight(hit.link);
    this.onHold(joint);
  }

  private move(event: PointerEvent): void {
    if (!this.grab || !this.model) {
      const onArm = event.buttons === 0 && (this.pick(event)?.link ?? 0) > 0;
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
    this.onDrag(joint, this.dragged[joint]);
  }

  private pick(event: PointerEvent) {
    if (!this.arm) return null;
    this.raycaster.setFromCamera(this.pointer(event), this.camera);
    const hit = this.raycaster.intersectObject(this.arm.group)[0];
    const link = hit ? this.arm.linkOf(hit.object) : null;
    return hit && link !== null ? { link, point: hit.point } : null;
  }

  private pointer(event: PointerEvent): Vector2 {
    const box = this.renderer.domElement.getBoundingClientRect();
    return new Vector2(
      ((event.clientX - box.left) / box.width) * 2 - 1,
      1 - ((event.clientY - box.top) / box.height) * 2,
    );
  }

  private resize(): void {
    const { clientWidth, clientHeight } = this.container;
    if (clientWidth === 0 || clientHeight === 0) return;
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.renderer.setSize(clientWidth, clientHeight);
    this.camera.aspect = clientWidth / clientHeight;
    this.camera.updateProjectionMatrix();
    this.draw();
  }

  private draw(): void {
    this.renderer.render(this.scene, this.camera);
  }
}
