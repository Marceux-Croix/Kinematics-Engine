/** The recent movement of each motor. Before the learning, this and the pictures are
 * all that the program has. */

/** How long a sample is kept, in milliseconds. */
const KEEP_MS = 60_000;
/** A shorter record than this does not fill the width. */
const SHORTEST_MS = 15_000;
/** Two samples are at least this far apart. */
const EVERY_MS = 250;
/** A motor moves when its position changed by more than this share of all that it
 * moved, in the last moment. No unit is needed. */
const MOVED_SHARE = 0.02;
/** The "last moment" that decides whether a motor moves, in milliseconds. */
const MOMENT_MS = 1500;
/** Smaller changes are noise of the sensor. */
const NOISE = 0.002;

/** The positions of all motors at one time. */
interface Sample {
  at: number;
  positions: (number | null)[];
}

/** Keeps the last minute of motor positions. */
export class MotorTrace {
  private samples: Sample[] = [];
  /** Lowest and highest position of each motor since the window opened, so that a small
   * movement is drawn small beside a large one of the same motor. */
  private reach: [number, number][] = [];

  /** Returns whether the sample was taken. */
  push(at: number, positions: (number | null)[]): boolean {
    const last = this.samples.at(-1);
    if (last && at - last.at < EVERY_MS) return false;
    this.samples.push({ at, positions });
    positions.forEach((position, motor) => {
      if (position === null) return;
      const [low, high] = this.reach[motor] ?? [position, position];
      this.reach[motor] = [Math.min(low, position), Math.max(high, position)];
    });
    while (this.samples[0]!.at < at - KEEP_MS) this.samples.shift();
    return true;
  }

  /** Returns whether the motor moved in the last moment. */
  isMoving(motor: number): boolean {
    const now = this.samples.at(-1);
    if (!now) return false;
    const recent = this.samples.filter(({ at }) => at >= now.at - MOMENT_MS);
    const moved = span(this.of(motor, recent));
    return moved > Math.max(NOISE, MOVED_SHARE * span(this.reach[motor] ?? []));
  }

  /** An SVG path in a box of the given size. The newest sample is at the right. */
  path(motor: number, width: number, height: number): string {
    const now = this.samples.at(-1);
    if (!now) return "";
    const [low, high] = this.reach[motor] ?? [0, 0];
    const size = high - low;
    const time = Math.max(SHORTEST_MS, now.at - this.samples[0]!.at);
    const isFlat = size <= NOISE;
    let path = "";
    let isBroken = true;
    for (const { at, positions } of this.samples) {
      const value = positions[motor] ?? null;
      if (value === null) {
        isBroken = true;
        continue;
      }
      const x = width * (1 - (now.at - at) / time);
      const y = isFlat ? height / 2 : height * (1 - (value - low) / size);
      path += `${isBroken ? "M" : "L"}${x.toFixed(1)} ${y.toFixed(1)}`;
      isBroken = false;
    }
    return path;
  }

  /** Returns the positions of one motor in these samples, without the missing ones. */
  private of(motor: number, samples: Sample[]): number[] {
    return samples.map(({ positions }) => positions[motor] ?? null).filter((value) => value !== null);
  }
}

/** Returns the difference between the largest and the smallest value, or 0 for none. */
const span = (values: number[]): number =>
  values.length === 0 ? 0 : Math.max(...values) - Math.min(...values);
