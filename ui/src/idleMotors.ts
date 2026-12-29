/** Says which motors move nothing that the cameras can see: those that the learned
 * model gives no part to. */

import type { Mechanism } from "./protocol";

export function idleMotors(model: Mechanism | null): string {
  const moved = new Set(model?.actuation?.terms.filter(({ ratio }) => ratio !== 0).map(({ motor }) => motor));
  const idle = (model?.actuators ?? []).map(({ address }) => address).filter((motor) => !moved.has(motor));
  if (idle.length === 0) return "";
  const [who, verb] = idle.length === 1 ? ["Motor", "moves"] : ["Motors", "move"];
  return `${who} ${idle.join(", ")} ${verb} nothing that the cameras can see.`;
}
