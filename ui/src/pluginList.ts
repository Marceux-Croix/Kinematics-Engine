/** Lists the plugins of one type and draws the controls that they declare. */

import { button, make } from "./elements";
import type { Hello, PluginControl, PluginInfo, PluginKind, Send } from "./protocol";

export class PluginList {
  readonly element = make("div", { className: "plugins" });
  private shown = "";

  constructor(
    private readonly kind: PluginKind,
    private readonly title: string,
    private readonly send: Send,
  ) {}

  hello({ plugins }: Hello): void {
    // A plugin with a mistake in its description has no type, so every list names it.
    const own = plugins.filter(({ kind }) => kind === this.kind || kind === null);
    // A redraw would take a slider out of the user's hand.
    const text = JSON.stringify(own);
    if (text === this.shown) return;
    this.shown = text;
    this.element.hidden = own.length === 0;
    this.element.replaceChildren(
      make("h3", {}, this.title),
      this.choice(own),
      ...own.flatMap((plugin) => this.details(plugin)),
    );
  }

  private choice(plugins: PluginInfo[]): HTMLElement {
    const select = make(
      "select",
      { ariaLabel: this.title },
      make("option", { value: "" }, "Built in"),
      ...plugins
        .filter(({ kind }) => kind !== null)
        .map(({ name, version }) => make("option", { value: name }, `${name} ${version}`)),
    );
    select.value = plugins.find(({ active }) => active)?.name ?? "";
    select.addEventListener("change", () => {
      this.send({ type: "use_plugin", kind: this.kind, name: select.value || null });
    });
    return select;
  }

  private details({ name, active, controls, problem }: PluginInfo): HTMLElement[] {
    const parts: HTMLElement[] = [];
    if (problem) parts.push(make("p", { className: "problem" }, `${name}: ${problem}`));
    if (!active) return parts;
    parts.push(...controls.map((control) => this.control(control)));
    const swap = () => this.send({ type: "swap_plugin", kind: this.kind });
    parts.push(button("Load its newest version", swap));
    return parts;
  }

  private control({ name, label, shape, min, max, value }: PluginControl): HTMLElement {
    const set = (value: number) => {
      this.send({ type: "set_control", kind: this.kind, control: name, value });
    };
    const input = make("input", { type: shape === "slider" ? "range" : "checkbox" });
    if (shape === "slider") {
      input.step = "any";
      input.min = String(min);
      input.max = String(max);
      input.value = String(value);
      input.addEventListener("change", () => set(input.valueAsNumber));
    } else {
      input.checked = value >= 0.5;
      input.addEventListener("change", () => set(input.checked ? 1 : 0));
    }
    return make("label", { className: "field" }, label, input);
  }
}
