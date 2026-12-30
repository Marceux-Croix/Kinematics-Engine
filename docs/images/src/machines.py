"""Drawings of the machines that the program is tried on. Each returns its skeleton points."""

from math import cos, radians, sin

from shapes import ground, hub, tube


def step(p, angle, length):
    """The place at a distance from p. Angles in degrees, clockwise, 0 to the right."""
    return (p[0] + length * cos(radians(angle)), p[1] + length * sin(radians(angle)))


def arm(c, foot, s=1.0, angles=(-103, -38, 28), shade="light"):
    """An arm with a gripper that stands on its foot. Returns base to tip."""
    x, y = foot
    ground(c, x + 34 * s, y + 4 * s, 120 * s, 17 * s)
    shoulder = (x, y - 58 * s)
    elbow = step(shoulder, angles[0], 150 * s)
    wrist = step(elbow, angles[1], 128 * s)
    hand = step(wrist, angles[2], 62 * s)
    tube(c, (x, y - 36 * s), shoulder, 60 * s, 52 * s, shade)
    c.rect(x - 46 * s, y - 14 * s, 92 * s, 18 * s, r=7 * s, fill="#aab0bc")
    tube(c, shoulder, elbow, 40 * s, 34 * s, shade)
    hub(c, shoulder, 29 * s, shade)
    tube(c, elbow, wrist, 31 * s, 27 * s, shade)
    hub(c, elbow, 24 * s, shade)
    tube(c, wrist, hand, 25 * s, 25 * s, shade)
    hub(c, wrist, 19 * s, shade)
    for side in (-1, 1):
        root = step(hand, angles[2] + 90, side * 12 * s)
        tube(c, step(root, angles[2], 6 * s), step(root, angles[2], 36 * s), 8 * s, 7 * s, "dark")
    tube(c, step(hand, angles[2] + 90, -15 * s), step(hand, angles[2] + 90, 15 * s), 17 * s, 17 * s, "dark")
    return [(x, y - 16 * s), shoulder, elbow, wrist, step(hand, angles[2], 34 * s)]


def robot_hand(c, foot, s=1.0):
    """A hand with four fingers of four joints. Returns one chain for each finger."""
    x, y = foot
    ground(c, x, y + 4 * s, 100 * s, 13 * s)
    c.rect(x - 46 * s, y - 12 * s, 92 * s, 16 * s, r=5 * s, fill="#343945")
    tube(c, (x, y - 10 * s), (x, y - 52 * s), 24 * s, 24 * s, "dark")
    c.rect(x - 52 * s, y - 112 * s, 100 * s, 70 * s, r=16 * s, fill="#343945")
    chains = []
    fingers = [((-37, -108), -96, 1.0), ((-5, -108), -90, 1.06), ((27, -108), -83, 0.98)]
    for (dx, dy), lean, long in fingers:
        chains.append(_finger(c, (x + dx * s, y + dy * s), [lean, lean + 3, lean + 9], [34 * long, 28 * long, 23 * long], s))
    chains.append(_finger(c, (x + 40 * s, y - 62 * s), [-18, -40, -68], [36, 30, 24], s))
    return chains


def _finger(c, root, angles, lengths, s):
    chain = [root]
    for angle, length in zip(angles, lengths):
        chain.append(step(chain[-1], angle, length * s))
    for i in range(3):
        tube(c, chain[i], chain[i + 1], 24 * s, 22 * s, "light" if i == 2 else "dark")
        hub(c, chain[i], 9 * s, "dark")
    return chain


def four_bar(c, foot, s=1.0):
    """A closed loop with one motor. Returns the loop: motor pin, two moving pins, far pin."""
    x, y = foot
    ground(c, x, y + 4 * s, 120 * s, 13 * s)
    c.rect(x - 108 * s, y - 12 * s, 216 * s, 16 * s, r=5 * s, fill="#343945")
    a, d = (x - 68 * s, y - 82 * s), (x + 72 * s, y - 82 * s)
    b, e = step(a, -105, 58 * s), step(d, -74, 92 * s)
    for pin in (a, d):
        tube(c, (pin[0], y - 10 * s), pin, 16 * s, 16 * s, "dark")
    tube(c, a, d, 17 * s, 17 * s, "dark")
    tube(c, a, b, 21 * s, 19 * s, "amber")
    tube(c, b, e, 20 * s, 20 * s, "light")
    tube(c, d, e, 21 * s, 19 * s, "teal")
    for pin in (a, b, e, d):
        hub(c, pin, 8 * s)
    return [a, b, e, d]
