/** Small helpers that make page elements. */

/** Makes an element of the given tag, sets these properties and adds the children. */
export function make<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  set: Partial<HTMLElementTagNameMap[K]> = {},
  ...children: (Node | string)[]
): HTMLElementTagNameMap[K] {
  const element = Object.assign(document.createElement(tag), set);
  element.append(...children);
  return element;
}

/** Makes a button that runs `onClick`. */
export const button = (label: string, onClick: () => void, className = "btn"): HTMLButtonElement => {
  const element = make("button", { type: "button", textContent: label, className });
  element.addEventListener("click", onClick);
  return element;
};

/** A part that stays closed until the user asks for it. */
export const drawer = (title: string, ...children: (Node | string)[]): HTMLDetailsElement =>
  make(
    "details",
    {},
    make("summary", { textContent: title }),
    make("div", { className: "drawer" }, ...children),
  );

/** Makes a labeled number field with its unit. Returns the whole field and the input in it. */
export function numberField(label: string, value: number, unit: string) {
  const input = make("input", { type: "number", step: "any", value: String(value) });
  const field = make("label", { className: "field" }, label, make("span", {}, input, unit));
  return { field, input };
}
