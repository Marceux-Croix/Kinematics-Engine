/** Shapes of the arm's links, placed by joint positions. */

import {
  CapsuleGeometry,
  Group,
  Mesh,
  MeshStandardMaterial,
  Quaternion,
  Vector3,
  type Object3D,
} from "three";
import { linkPoses } from "./kinematics";
import type { Mechanism } from "./protocol";

const LINK_COLORS = [0x4a545c, 0xe9e6df, 0xc9ced2];
const MOTION = 0x0b6bcb;
const UP = new Vector3(0, 1, 0);

export class ArmMesh {
  readonly group = new Group();
  private readonly links: Group[];

  constructor(
    private readonly model: Mechanism,
    private readonly ghost: boolean,
  ) {
    this.links = model.links.map((link, index) => {
      const group = new Group();
      group.matrixAutoUpdate = false;
      group.userData.link = index;
      for (const [start, end, radius] of link.shape) {
        const from = new Vector3(...start);
        const along = new Vector3(...end).sub(from);
        const mesh = new Mesh(
          new CapsuleGeometry(radius, along.length(), 8, 24),
          new MeshStandardMaterial({
            color: ghost ? MOTION : LINK_COLORS[index % LINK_COLORS.length],
            roughness: 0.6,
            transparent: ghost,
            opacity: ghost ? 0.3 : 1,
            depthWrite: !ghost,
          }),
        );
        mesh.position.copy(from).addScaledVector(along, 0.5);
        mesh.quaternion.copy(new Quaternion().setFromUnitVectors(UP, along.normalize()));
        group.add(mesh);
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
      for (const mesh of group.children as Mesh<CapsuleGeometry, MeshStandardMaterial>[]) {
        mesh.material.emissive.setHex(index === link ? MOTION : 0);
        mesh.material.emissiveIntensity = 0.45;
      }
    });
  }

  linkOf(object: Object3D): number | null {
    const link: unknown = object.parent?.userData.link;
    return typeof link === "number" ? link : null;
  }

  dispose(): void {
    for (const mesh of this.links.flatMap((link) => link.children) as Mesh<
      CapsuleGeometry,
      MeshStandardMaterial
    >[]) {
      mesh.geometry.dispose();
      mesh.material.dispose();
    }
    this.group.removeFromParent();
  }
}
