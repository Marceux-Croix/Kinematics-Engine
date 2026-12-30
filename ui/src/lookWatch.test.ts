import { expect, test } from "vitest";
import { LookWatch } from "./lookWatch";
import type { ArmState } from "./protocol";
import { ready } from "./testMachine";

const started = () => {
  const look = new LookWatch();
  look.ask(2);
  look.start(0);
  return look;
};
const looking: ArmState = { ...ready, job: { kind: "look_at_joint", joint: 2 }, learning: 0.2 };

test("a look goes back, looks, and ends", () => {
  const look = started();
  look.see({ ...ready, busy: true }, 20_000);
  expect(look.phase).toBe("returning");
  look.see({ ...looking, learning: null }, 20_500);
  expect(look.phase).toBe("returning");
  look.see(looking, 21_000);
  expect(look.phase).toBe("looking");
  look.see(ready, 22_000);
  expect([look.phase, look.joint]).toEqual(["none", null]);
});

test("Stop and silence end a look that did not begin", () => {
  const stopped = started();
  stopped.see({ ...ready, mode: "stopped" }, 1);
  expect(stopped.phase).toBe("none");
  const silent = started();
  silent.see(ready, 5_000);
  expect(silent.phase).toBe("returning");
  silent.see(ready, 11_000);
  expect(silent.phase).toBe("none");
});

test("after a reload, the report says which job runs", () => {
  const look = new LookWatch();
  look.see({ ...ready, job: { kind: "learning" }, learning: 0.5 }, 0);
  expect(look.isRunning).toBe(false);
  look.see(looking, 1);
  expect([look.phase, look.joint]).toEqual(["looking", 2]);
  look.see({ ...ready, job: { kind: "touch_table" }, learning: 0.1 }, 2);
  expect([look.phase, look.target, look.joint]).toEqual(["looking", "table", null]);
});
