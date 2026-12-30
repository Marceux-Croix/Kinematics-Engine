/** Lists what the user told the program, with what the program made of it. */

import { button, make } from "./elements";
import type { Fact } from "./helpsProtocol";
import { factTitle } from "./helpWords";
import type { Mechanism, Send } from "./protocol";

/** The word that stands beside a fact that is not in use. */
const TAGS = { used: "Used", waiting: "Waiting", not_used: "Not used" };

/** The list of facts. */
export class FactsGiven {
  readonly element = make("section", { className: "given", hidden: true });
  private readonly list = make("ul");
  private shown = "";

  /** `send` passes a command to the program. */
  constructor(private readonly send: Send) {
    this.element.append(make("h3", {}, "What you told the program"), this.list);
  }

  show(facts: Fact[], model: Mechanism | null): void {
    this.element.hidden = facts.length === 0;
    const titles = facts.map((fact) => factTitle(fact, model));
    const text = JSON.stringify([facts, titles]);
    if (text === this.shown) return;
    this.shown = text;
    this.list.replaceChildren(
      ...facts.map((fact, i) => {
        const remove = button("Remove", () => this.send({ type: "remove_fact", id: fact.id }), "btn bare");
        remove.ariaLabel = `Remove: ${titles[i]}`;
        const item = make(
          "li",
          {},
          make("b", {}, titles[i]!),
          remove,
          make("p", {}, make("span", { className: "tag" }, TAGS[fact.status]), ` ${fact.text}`),
        );
        item.dataset.status = fact.status;
        return item;
      }),
    );
  }
}
