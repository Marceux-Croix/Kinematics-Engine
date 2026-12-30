// @vitest-environment happy-dom
/** The second look on the Model screen: the question, the command, and Stop. */

import { expect, test, vi } from "vitest";
import { LookWatch } from "./lookWatch";
import { ModelPanel } from "./panels/model";
import { helped, machine, outbox } from "./testHelps";
import { known, ready } from "./testMachine";

test("the screen asks before the machine moves, and shows the look until Stop", () => {
  const look = new LookWatch();
  const hooks = { redraw: vi.fn(), confirm: vi.fn() };
  const panel = new ModelPanel(outbox().send, look, hooks);
  const message = { ...helped(), model: { ...machine, millimeters_per_unit: known(500) } };
  panel.hello(message);
  look.ask(2);
  const question = panel.action(ready, message)!;
  expect(question.ask).toContain("Check that nobody is near");
  expect(question.command).toEqual({ type: "look_at_joint", joint: 2 });
  question.act!();
  expect(look.phase).toBe("returning");
  expect(panel.head(ready, message).title).toBe("Looking at joint 3");
  expect(panel.action(ready, message)).toBeNull();
  panel.state({ ...ready, job: { kind: "look_at_joint", joint: 2 }, learning: 0.5 });
  panel.refused();
  expect(look.phase).toBe("looking");
  panel.state({ ...ready, mode: "stopped" });
  expect(look.phase).toBe("none");
});
