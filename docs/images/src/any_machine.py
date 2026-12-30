"""The kinds of machine that the program has learned in simulation, at least in some runs."""

from canvas import Canvas
from machines import arm, four_bar, robot_hand
from shapes import joint_dot, skeleton
from tokens import INK, PANEL

CARD_W, CARD_H = 368, 330


def bones(c, chain, scale=0.85, closed=False):
    skeleton(c, chain + chain[:1] if closed else chain, scale)
    for p in chain:
        joint_dot(c, p, scale)


def draw_arm(c, x, y):
    bones(c, arm(c, (x + 158, y + 292), 0.74))


def draw_hand(c, x, y):
    for chain in robot_hand(c, (x + 180, y + 296), 1.0):
        bones(c, chain, 0.55)


def draw_four_bar(c, x, y):
    bones(c, four_bar(c, (x + 184, y + 288), 1.0), closed=True)


MACHINES = [("Robot arm", draw_arm), ("Four-bar linkage", draw_four_bar), ("Robot hand", draw_hand)]


def build():
    c = Canvas(1200, 378, "Three kinds of machine", "Drawings of a robot arm, a four-bar linkage and a robot hand.")
    for i, (name, draw) in enumerate(MACHINES):
        x, y = 24 + i * (CARD_W + 24), 24
        c.rect(x, y, CARD_W, CARD_H, fill=PANEL)
        c.text(x + 24, y + 44, name, 26, 700, INK, tracking=-0.3)
        draw(c, x, y)
    c.save("any-machine.svg")
