// @vitest-environment happy-dom
import { expect, test } from "vitest";
import { LengthForm } from "./lengthForm";
import { helped, outbox } from "./testHelps";
import { known } from "./testMachine";

const form = () => {
  const out = outbox();
  const length = new LengthForm(out.send, () => {});
  const [distance, ruler] = length.element.querySelectorAll("input");
  return { ...out, length, distance: distance!, ruler: ruler! };
};

test("the first length sets the size, and another ruler error is told too", () => {
  const { length, distance, ruler, sent } = form();
  length.hello(helped());
  length.submit();
  expect(sent).toEqual([]);
  expect(length.element.querySelector(".problem")!.textContent).toBe("Enter the distance in millimeters.");
  distance.value = "120";
  length.submit();
  expect(sent).toEqual([{ type: "set_length", joints: [0, 1], millimeters: 120 }]);
  distance.value = "120";
  ruler.value = "0.5";
  length.submit();
  expect(sent.at(-1)).toEqual({ type: "add_length", joints: [0, 1], millimeters: 120, error: 0.5 });
});

test("with a size, a length is a fact, and the advice picks the joints", () => {
  const { length, distance, sent } = form();
  const message = helped([], { kind: "measure_length", joints: [1, 2], text: "" });
  length.hello({ ...message, model: { ...message.model!, millimeters_per_unit: known(500) } });
  expect(length.joints).toEqual([1, 2]);
  distance.value = "80";
  length.submit();
  expect(sent).toEqual([{ type: "add_length", joints: [1, 2], millimeters: 80, error: 1 }]);
});
