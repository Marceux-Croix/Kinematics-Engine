// @vitest-environment happy-dom
import { expect, test } from "vitest";
import { RelationForm } from "./relationForm";
import { helped, named, outbox, press } from "./testHelps";

test("a relation needs a choice, then it is sent", () => {
  const { sent, send } = outbox();
  const form = new RelationForm(send, () => {});
  document.body.append(form.element);
  form.hello(helped([], { kind: "state_relation", joints: [1, 2], text: "" }));
  const add = named(form.element, "Add this fact");
  expect(add.disabled).toBe(true);
  press(form.element.querySelector('input[value="right_angle"]'));
  expect(add.disabled).toBe(false);
  press(add);
  expect(sent).toEqual([{ type: "add_relation", joints: [1, 2], relation: "right_angle" }]);
});
