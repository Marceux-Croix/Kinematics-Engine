"""The card that chat programs and social networks show for a link to the repository."""

from canvas import Canvas
from machines import arm
from shapes import camera, cone, joint_dot, skeleton, turn
from tokens import DIM, INK, PANEL, TEAL, VIOLET, WHITE

WIDTH, HEIGHT = 1280, 640
STAGE = 640  # the picture starts here and goes to the right edge


def build():
    c = Canvas(
        WIDTH, HEIGHT, "Kinematics Engine",
        "A robot learns its own body from a webcam. Open source, simulation only so far. "
        "A robot arm with its joints marked, and a webcam that looks at it.",
    )
    c.rect(0, 0, WIDTH, HEIGHT, r=0, fill=WHITE)
    c.rect(STAGE, 0, WIDTH - STAGE, HEIGHT, r=0, fill=PANEL)
    c.add(f'<clipPath id="stage"><rect x="{STAGE}" y="0" width="{WIDTH - STAGE}" height="{HEIGHT}"/></clipPath>')
    c.add('<g clip-path="url(#stage)">')
    for r in (190, 320, 450, 600):
        c.add(f'<ellipse cx="850" cy="560" rx="{r}" ry="{r * 0.22:g}" fill="none" stroke="#dcdee4" stroke-width="2"/>')
    eye, aim = (1176, 452), (890, 300)
    cone(c, eye, aim, spread=21, reach=620)
    points = arm(c, (800, 552), 1.62, angles=(-97, -27, 36))
    c.add("</g>")
    skeleton(c, points, 1.75)
    for p in points:
        joint_dot(c, p, 1.75)
    for p, r, a, b in ((points[1], 70, 150, 250), (points[2], 60, 165, 285)):
        turn(c, p, r, a, b, VIOLET, 5, 17)
    camera(c, eye, aim, 1.9)

    c.path("M126 100A34 34 0 1 0 139 120", stroke=TEAL, sw=10)
    c.circle(135, 100, 10.5, fill=INK)
    c.text(62, 268, "Kinematics", 92, 700, INK, tracking=-2.4)
    c.text(62, 362, "Engine", 92, 700, INK, tracking=-2.4)
    c.lines(66, 438, ["A robot learns its own body", "from a webcam."], size=40, leading=1.3, weight=500, fill="#303542")
    c.text(66, 566, "Open source. Simulation only so far.", 26, 400, DIM)
    c.save("social-card.svg")
