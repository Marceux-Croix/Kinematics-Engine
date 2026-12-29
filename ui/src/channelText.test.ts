import { expect, test } from "vitest";
import { channelName, channelValue } from "./channelText";

const channel = (unit: string) => ({ id: "out1", quantity: "heat", unit, range: [0, 1] as [number, number] });

test("a value is written with its unit", () => {
  expect(channelName(channel("fraction"))).toBe("Heat (out1)");
  expect(channelValue(channel("fraction"), 0.25)).toBe("25 %");
  expect(channelValue(channel("celsius"), 21.96)).toBe("22.0 celsius");
  expect(channelValue(channel("celsius"), null)).toBe("No value");
});
