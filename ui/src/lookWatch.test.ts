import { expect, test } from "vitest";
import { LookWatch } from "./lookWatch";
import { ready } from "./testMachine";

const started = () => {
  const look = new LookWatch();
  look.ask(2);
  look.start(0);
  return look;
};

test("a look goes back, looks, and ends", () => {
  const look = started();
  look.see({ ...ready, busy: true }, 20_000);
  expect(look.phase).toBe("returning");
  look.see({ ...ready, learning: 0.2 }, 21_000);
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
