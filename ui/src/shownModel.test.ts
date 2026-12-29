import { expect, test } from "vitest";
import { ShownModel } from "./shownModel";
import { model } from "./testMachine";

const other = { ...model, joints: [model.joints[0]!] };

test("a draft stands in for the model until it ends", () => {
  const shown = new ShownModel();
  expect(shown.setDraft(model)).toEqual({ model, isDraft: true, reframe: true });
  expect(shown.setDraft(other)).toEqual({ model: other, isDraft: true, reframe: false });
  // The learned model waits behind the draft, then takes its place.
  expect(shown.setLearned(model)).toBeNull();
  expect(shown.setDraft(null)).toEqual({ model, isDraft: false, reframe: true });
});

test("a draft that ends without a model leaves nothing", () => {
  const shown = new ShownModel();
  shown.setDraft(model);
  expect(shown.setDraft(null)).toEqual({ model: null, isDraft: false, reframe: true });
  expect(shown.setDraft(null)).toBeNull();
});

test("the same learned model again changes nothing", () => {
  const shown = new ShownModel();
  expect(shown.setLearned(model)?.model).toBe(model);
  expect(shown.setLearned(structuredClone(model))).toBeNull();
});
