/** Lists the plugins of one type and draws the controls that they declare. */

import { button, make } from "./elements";
import type { Hello, PluginControl, PluginInfo, PluginKind, Send } from "./protocol";

/** The plugins of one type. A plugin is an add-on that replaces a built-in part of the program. */
export class PluginList {
  readonly element = make("div", { className: "plugins" });
  private shown = "";

  /** `title` heads the list; `send` passes a command to the program. */
  constructor(
    private readonly kind: PluginKind,
    private readonly title: string,
    private readonly send: Send,
  ) {}

  /** Draws the list again, but only when these plugins changed. */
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

  /** Makes the drop-down list that chooses the plugin in use. */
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

  /** Returns the fault text of a plugin and, when it is in use, its controls. */
  private details({ name, active, controls, problem }: PluginInfo): HTMLElement[] {
    const parts: HTMLElement[] = [];
    if (problem) parts.push(make("p", { className: "problem" }, `${name}: ${problem}`));
    if (!active) return parts;
    parts.push(...controls.map((control) => this.control(control)));
    const swap = () => this.send({ type: "swap_plugin", kind: this.kind });
    parts.push(button("Load its newest version", swap));
    return parts;
  }

  /** Makes one slider or switch of a plugin. */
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
