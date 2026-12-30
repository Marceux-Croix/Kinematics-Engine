/** A slider for each output of the machine and the reading of each input. */

import { channelName, channelValue } from "./channelText";
import { make } from "./elements";
import type { ArmState, Channel, Hello, Send } from "./protocol";

/** The controls of one output of the machine. */
interface Output {
  channel: Channel;
  slider: HTMLInputElement;
  shown: HTMLElement;
  /** While the user moves the slider, reports do not move it. */
  held: boolean;
}

/** The controls of the outputs (such as a pump) and the readings of the inputs (such as a
 * sensor). */
export class ChannelList {
  readonly element = make("div");
  private outputs: Output[] = [];
  private inputs: { channel: Channel; shown: HTMLElement }[] = [];
  /** The list of outputs and inputs as text, to notice a change. */
  private known = "";

  /** `send` passes a command to the program. */
  constructor(private readonly send: Send) {}

  /** Makes the controls again, but only when the outputs or inputs changed. */
  hello({ outputs, inputs }: Hello): void {
    const known = JSON.stringify([outputs, inputs]);
    if (known === this.known) return;
    this.known = known;
    this.outputs = outputs.map((channel) => this.output(channel));
    this.inputs = inputs.map((channel) => ({ channel, shown: make("b") }));
    this.element.replaceChildren(
      ...this.outputs.map(({ channel, slider, shown }) =>
        make("label", { className: "field" }, channelName(channel), make("span", {}, slider, shown)),
      ),
      ...this.inputs.map(({ channel, shown }) =>
        make("p", { className: "field" }, channelName(channel), shown),
      ),
    );
  }

  /** Shows what each output is set to and what each input reads. */
  update(values: ArmState["outputs"], readings: ArmState["readings"]): void {
    for (const output of this.outputs) {
      const value = values.find(({ id }) => id === output.channel.id)?.value;
      output.shown.textContent = channelValue(output.channel, value);
      if (!output.held && value !== undefined) output.slider.value = String(value);
    }
    for (const { channel, shown } of this.inputs) {
      shown.textContent = channelValue(channel, readings.find(({ id }) => id === channel.id)?.value);
    }
  }

  /** Makes the slider of one output. It sends the value when the user lets go. */
  private output(channel: Channel): Output {
    const [low, high] = channel.range;
    const slider = make("input", {
      type: "range",
      min: String(low),
      max: String(high),
      step: String((high - low) / 100),
      ariaLabel: channelName(channel),
    });
    const output = { channel, slider, shown: make("b"), held: false };
    slider.addEventListener("input", () => (output.held = true));
    slider.addEventListener("change", () => {
      output.held = false;
      this.send({ type: "set_output", output: channel.id, value: Number(slider.value) });
    });
    return output;
  }
}
