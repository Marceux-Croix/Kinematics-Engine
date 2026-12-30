// @vitest-environment happy-dom
import { expect, test } from "vitest";
import { FactsGiven } from "./factsGiven";
import { machine, named, outbox, press } from "./testHelps";

test("each fact shows the text of the program and can be removed", () => {
  const { sent, send } = outbox();
  const list = new FactsGiven(send);
  list.show([], machine);
  expect(list.element.hidden).toBe(true);
  const text = "Does not fit: it is off by 4.1 degrees. It is not used.";
  list.show(
    [{ id: 2, kind: "relation", joints: [1, 2], relation: "right_angle", tolerance: null, status: "not_used", text }],
    machine,
  );
  const item = list.element.querySelector("li")!;
  expect(item.dataset.status).toBe("not_used");
  expect(item.textContent).toContain(`Not used ${text}`);
  press(named(list.element, "Remove"));
  expect(sent).toEqual([{ type: "remove_fact", id: 2 }]);
});
