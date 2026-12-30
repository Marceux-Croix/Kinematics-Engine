/** Shapes of the machine's links (its rigid parts), placed by joint positions. */

import {
  type BufferGeometry,
  CapsuleGeometry,
  Color,
  Group,
  Mesh,
  MeshStandardMaterial,
  Quaternion,
  Vector3,
  type Object3D,
} from "three";
import { ConvexGeometry } from "three/addons/geometries/ConvexGeometry.js";
import { NOT_KNOWN, PAGE, PARTS, PRIMARY, UNSEEN_PALE } from "./colors";
import { linkPoses } from "./kinematics";
import { radiiOf, shellOf } from "./linkShape";
import type { Mechanism } from "./protocol";

/** The axis along which the 3D library makes a capsule (a bar with round ends). */
const UP = new Vector3(0, 1, 0);

/** A mesh has one material, or one for each group of its triangles. */
type Look = MeshStandardMaterial | MeshStandardMaterial[];

const materialsOf = (link: Group) =>
  (link.children as Mesh<BufferGeometry, Look>[]).flatMap((mesh) => mesh.material);

/** The drawn parts of one machine. */
export class ArmMesh {
  readonly group = new Group();
  private readonly links: Group[];

  /** `ghost` draws the pale copy that shows a goal. A part with a solid shape is drawn as that
   * surface. Another part is drawn as a shell around its points when it is wide, else as bars.
   * `bodies` has the surface of each link, so that the machine and its ghost can share them. */
  constructor(
    private readonly model: Mechanism,
    private readonly ghost: boolean,
    bodies: (BufferGeometry | null)[],
  ) {
    // A part whose joint is not known has a place that is only a guess.
    const guessed = new Set(
      model.joints.filter(({ axis }) => axis.status === "unknown").map(({ child }) => child),
    );
    const radii = radiiOf(model.links);
    this.links = model.links.map((link, index) => {
      const isGuess = !ghost && guessed.has(index);
      const own = isGuess ? NOT_KNOWN : PARTS[index % PARTS.length]!;
      const group = new Group();
      group.matrixAutoUpdate = false;
      group.userData.link = index;
      const material = (color: number | Color) =>
        new MeshStandardMaterial({
          color: ghost ? PRIMARY : color,
          roughness: 0.6,
          transparent: ghost || isGuess,
          opacity: ghost ? 0.25 : isGuess ? 0.45 : 1,
          depthWrite: !ghost,
          // Where both have the same place, only the machine shows.
          polygonOffset: ghost,
          polygonOffsetFactor: 2,
          polygonOffsetUnits: 2,
        });
      const add = (geometry: BufferGeometry, look: Look = material(own)) => {
        const mesh = new Mesh(geometry, look);
        mesh.castShadow = !ghost;
        group.add(mesh);
        return mesh;
      };
      const body = bodies[index];
      // The second material is for the sides that no camera saw. The ghost has one color.
      const pale = () => new Color(own).lerp(new Color(PAGE), UNSEEN_PALE);
      if (body) add(body, ghost ? material(own) : [material(own), material(pale())]);
      const shell = body ? null : shellOf(link);
      if (shell) add(new ConvexGeometry(shell));
      for (const [bar, [start, end]] of body || shell ? [] : link.shape.entries()) {
        const from = new Vector3(...start);
        const along = new Vector3(...end).sub(from);
        const mesh = add(new CapsuleGeometry(radii[index]![bar]!, along.length(), 8, 24));
        mesh.position.copy(from).addScaledVector(along, 0.5);
        mesh.quaternion.copy(new Quaternion().setFromUnitVectors(UP, along.normalize()));
      }
      this.group.add(group);
      return group;
    });
  }

  /** Moves every part to these joint positions. */
  place(positions: number[]): void {
    linkPoses(this.model, positions).forEach((pose, index) => {
      const link = this.links[index]!;
      link.matrix.copy(pose);
      link.matrixWorldNeedsUpdate = true;
    });
  }

  /** Makes one link glow, or none. The ghost never glows. */
  highlight(link: number | null): void {
    if (this.ghost) return;
    this.links.forEach((group, index) => {
      for (const material of materialsOf(group)) {
        material.emissive.setHex(index === link ? PRIMARY : 0);
        material.emissiveIntensity = 0.6;
      }
    });
  }

  /** Returns the number of the link that a drawn shape belongs to, or null. */
  linkOf(object: Object3D): number | null {
    const link: unknown = object.parent?.userData.link;
    return typeof link === "number" ? link : null;
  }

  /** Frees the graphics memory and removes the parts from the scene. */
  dispose(): void {
    for (const link of this.links) {
      for (const mesh of link.children as Mesh[]) mesh.geometry.dispose();
      for (const material of materialsOf(link)) material.dispose();
    }
    this.group.removeFromParent();
  }
}
