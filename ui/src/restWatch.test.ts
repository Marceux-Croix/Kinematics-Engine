import { expect, test } from "vitest";
import { RestWatch } from "./restWatch";
import { ready } from "./testMachine";

const busy = { ...ready, busy: true };

test("a drag that arrived is rest, after a moment", () => {
  const watch = new RestWatch();
  expect(watch.isBusy({ ...busy, goals: [0.4] }, 0)).toBe(true);
  expect(watch.isBusy(busy, 5000)).toBe(true);
  expect(watch.isBusy(busy, 7000)).toBe(false);
});

test("a joint on its way and a running sequence are never rest", () => {
  const watch = new RestWatch();
  for (const now of [0, 9000]) {
    expect(watch.isBusy({ ...busy, goals: [0.4] }, now)).toBe(true);
    expect(watch.isBusy({ ...busy, running: { step: 1, paused: true } }, now)).toBe(true);
  }
  expect(watch.isBusy(ready, 9100)).toBe(false);
});
