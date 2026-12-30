"""Four steps: move a motor, follow points, calculate the shape, check the answer."""

from canvas import Canvas
from machines import arm
from shapes import arrow, camera, cone, joint_dot, point_mark, skeleton, turn
from tokens import AMBER, AMBER_SOFT, DIM, GREEN, INK, PANEL, TEAL, TEAL_SOFT, VIOLET, WHITE

W, H = 1200, 1060
CARD_W, CARD_H = 564, 494
POSE = (-100, -30, 34)
BEFORE = (-112, -44, 22)


def card(c, x, y, number, title, texts):
    c.rect(x, y, CARD_W, CARD_H, fill=PANEL)
    c.circle(x + 44, y + 46, 21, fill=INK)
    c.text(x + 44, y + 54, str(number), 23, 700, WHITE, "middle")
    c.text(x + 80, y + 56, title, 29, 700, INK, tracking=-0.3)
    c.lines(x + 24, y + 108, texts, size=21, leading=1.4, fill=DIM)


def ghost(c, foot, angles):
    c.add('<g opacity="0.3">')
    points = arm(c, foot, 0.95, angles)
    c.add("</g>")
    return points


def move(c, x, y):
    foot = (x + 200, y + 464)
    ghost(c, foot, (POSE[0], -48, 18))
    points = arm(c, foot, 0.95, POSE)
    elbow, wrist = points[2], points[3]
    turn(c, elbow, 66, -50, -18)
    c.circle(*elbow, 37, fill="none", stroke=VIOLET, sw=2.5, extra='stroke-dasharray="6 6"')


def follow(c, x, y):
    foot = (x + 230, y + 464)
    old = ghost(c, foot, BEFORE)
    new = arm(c, foot, 0.95, POSE)
    for i in (1, 2, 3):
        for t in (0.3, 0.7):
            a = tuple(old[i][k] + (old[i + 1][k] - old[i][k]) * t for k in (0, 1))
            b = tuple(new[i][k] + (new[i + 1][k] - new[i][k]) * t for k in (0, 1))
            c.line(*a, *b, VIOLET, 2, 'opacity="0.6" stroke-dasharray="1 5"')
            c.circle(*a, 4, fill=PANEL, stroke=VIOLET, sw=1.6)
            point_mark(c, b, 5.5)


def solve(c, x, y):
    foot = (x + 236, y + 464)
    for place, target in (((x + 46, y + 392), (x + 250, y + 300)), ((x + 516, y + 236), (x + 250, y + 340))):
        cone(c, place, target, spread=14)
    points = arm(c, foot, 0.95, POSE)
    skeleton(c, points)
    # An axis through each joint, the one thing that the fit must find.
    for p, angle in ((points[1], (58, -20)), (points[2], (54, -34)), (points[3], (46, -40))):
        dx, dy = angle
        c.line(p[0] - dx, p[1] - dy, p[0] + dx, p[1] + dy, VIOLET, 3.2, 'stroke-dasharray="11 6"')
    for p in points:
        joint_dot(c, p)
    camera(c, (x + 46, y + 392), (x + 250, y + 300), 1.15)
    camera(c, (x + 516, y + 236), (x + 250, y + 340), 1.15)


def check(c, x, y):
    foot = (x + 210, y + 464)
    points = arm(c, foot, 0.95, POSE)
    skeleton(c, points[:4])
    a, b = points[3], points[4]
    c.line(*a, *b, AMBER, 4, 'stroke-dasharray="5 7"')
    for p in points[:4]:
        joint_dot(c, p)
    for p in points[1:3]:
        c.circle(*p, 17, fill="none", stroke=GREEN, sw=3)
    c.circle(*points[3], 19, fill=AMBER_SOFT, stroke=AMBER, sw=2.4, extra='stroke-dasharray="5 4"')
    c.text(points[3][0], points[3][1] + 7.5, "?", 22, 700, AMBER, "middle")


def build():
    c = Canvas(
        W, H, "How it works",
        "Four steps: the machine moves one motor, the program follows points in the pictures, "
        "calculates the shape of the machine and the position of the webcams, and marks the joints that it could not learn.",
    )
    steps = [
        ("It moves one motor", ["The machine makes a small move and stops,", "so that the webcam gets a sharp picture."], move),
        ("It follows points", ["It tracks points on the surface to see", "which parts moved, and how far."], follow),
        ("It calculates the shape", ["It finds where each joint is, how it", "turns, and where each webcam stands."], solve),
        ("It checks its answer", ["A joint that it could not see well enough", "is marked as not learned."], check),
    ]
    for i, (title, texts, draw) in enumerate(steps):
        x, y = 24 + (i % 2) * (CARD_W + 24), 24 + (i // 2) * (CARD_H + 24)
        card(c, x, y, i + 1, title, texts)
        draw(c, x, y)
    c.save("how-it-works.svg")
