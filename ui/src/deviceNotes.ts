/** What belongs to the machine but to no part that can be drawn: motors with a note of
 * the model, and outputs and inputs. */

import { channelName } from "./channelText";
import { sentence } from "./jointFacts";
import type { Channel, Mechanism } from "./protocol";

/** Returns one line of text for each motor note, output and input. */
export function deviceNotes(model: Mechanism | null, outputs: Channel[], inputs: Channel[]): string[] {
  const motors = Object.entries(model?.motor_notes ?? {});
  return [
    ...motors.map(([motor, note]) => `Motor ${motor}: ${sentence(note)}`),
    ...outputs.map((channel) => `Output: ${channelName(channel)}`),
    ...inputs.map((channel) => `Input: ${channelName(channel)}`),
  ];
}
