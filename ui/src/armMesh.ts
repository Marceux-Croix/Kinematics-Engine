/** Shapes of the machine's links, placed by joint positions. */

import {
  type BufferGeometry,
  CapsuleGeometry,
  Group,
  Mesh,
  MeshStandardMaterial,
  Quaternion,
  Vector3,
  type Object3D,
} from "three";
import { ConvexGeometry } from "three/addons/geometries/ConvexGeometry.js";
import { NOT_KNOWN, PARTS, PRIMARY } from "./colors";
import { linkPoses } from "./kinematics";
import { radiiOf, shellOf } from "./linkShape";
import type { Mechanism } from "./protocol";

const UP = new Vector3(0, 1, 0);

export class ArmMesh {
  readonly group = new Group();
  private readonly links: Group[];

  constructor(
    private readonly model: Mechanism,
    private readonly ghost: boolean,
  ) {
    // A part whose joint is not known has a place that is only a guess.
    const guessed = new Set(
      model.joints.filter(({ axis }) => axis.status === "unknown").map(({ child }) => child),
    );
    const radii = radiiOf(model.links);
    this.links = model.links.map((link, index) => {
      const isGuess = !ghost && guessed.has(index);
      const own = isGuess ? NOT_KNOWN : PARTS[index % PARTS.length];
      const group = new Group();
      group.matrixAutoUpdate = false;
      group.userData.link = index;
      const add = (geometry: BufferGeometry) => {
        const mesh = new Mesh(
          geometry,
          new MeshStandardMaterial({
            color: ghost ? PRIMARY : own,
            roughness: 0.6,
            transparent: ghost || isGuess,
            opacity: ghost ? 0.25 : isGuess ? 0.45 : 1,
            depthWrite: !ghost,
            // Where both have the same place, only the machine shows.
            polygonOffset: ghost,
            polygonOffsetFactor: 2,
            polygonOffsetUnits: 2,
          }),
        );
        mesh.castShadow = !ghost;
        group.add(mesh);
        return mesh;
      };
      const shell = shellOf(link);
      if (shell) add(new ConvexGeometry(shell));
      for (const [bar, [start, end]] of shell ? [] : link.shape.entries()) {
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

  place(positions: number[]): void {
    linkPoses(this.model, positions).forEach((pose, index) => {
      const link = this.links[index]!;
      link.matrix.copy(pose);
      link.matrixWorldNeedsUpdate = true;
    });
  }

  highlight(link: number | null): void {
    if (this.ghost) return;
    this.links.forEach((group, index) => {
      for (const mesh of group.children as Mesh<BufferGeometry, MeshStandardMaterial>[]) {
        mesh.material.emissive.setHex(index === link ? PRIMARY : 0);
        mesh.material.emissiveIntensity = 0.6;
      }
    });
  }

  linkOf(object: Object3D): number | null {
    const link: unknown = object.parent?.userData.link;
    return typeof link === "number" ? link : null;
  }

  dispose(): void {
    for (const mesh of this.links.flatMap((link) => link.children) as Mesh<BufferGeometry, MeshStandardMaterial>[]) {
      mesh.geometry.dispose();
      mesh.material.dispose();
    }
    this.group.removeFromParent();
  }
}
