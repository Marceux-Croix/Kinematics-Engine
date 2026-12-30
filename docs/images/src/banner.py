"""The wide header: the name, the one line, and a machine whose skeleton appears."""

from canvas import Canvas
from machines import arm
from shapes import camera, cone, joint_dot, skeleton, turn
from tokens import AMBER, DIM, INK, PANEL, TEAL, TEAL_SOFT, VIOLET

MOTION = """
@media (prefers-reduced-motion: no-preference){
.bone{stroke-dasharray:1 1;animation:draw 2.2s cubic-bezier(.4,0,.2,1) .5s both}
.dot{animation:show .4s ease-out both}
.axis{animation:show .6s ease-out 2.7s both}
}
@keyframes draw{from{stroke-dashoffset:1}to{stroke-dashoffset:0}}
@keyframes show{from{opacity:0}to{opacity:1}}
"""


def build():
    c = Canvas(
        1280, 440, "Kinematics Engine",
        "Plug in a machine. Point a webcam at it. It learns how its own body works. "
        "A robot arm with its joints marked, and a webcam that looks at it.",
    )
    c.style = MOTION
    c.add('<clipPath id="stage"><rect x="648" y="16" width="616" height="408" rx="12"/></clipPath>')
    c.rect(648, 16, 616, 408, fill=PANEL)
    c.add('<g clip-path="url(#stage)">')
    for r in (150, 250, 350, 460):
        c.add(f'<ellipse cx="900" cy="378" rx="{r}" ry="{r * 0.22:g}" fill="none" stroke="#e3e4e8" stroke-width="1.5"/>')
    cone(c, (1204, 318), (940, 206), spread=21, reach=470)
    points = arm(c, (846, 374), 1.12, angles=(-97, -27, 36))
    c.add("</g>")

    skeleton(c, points, 1.15, classes="bone")
    for i, p in enumerate(points):
        joint_dot(c, p, 1.15, extra=f'class="dot" style="animation-delay:{0.5 + i * 0.5:g}s"')
    # The learned joint axes: a turn around each of the three moving joints.
    c.add('<g class="axis">')
    for p, r, a, b in ((points[1], 48, 150, 250), (points[2], 41, 165, 285), (points[3], 36, 215, 325)):
        turn(c, p, r, a, b, VIOLET, 3, 11)
    c.add("</g>")
    camera(c, (1204, 318), (940, 206), 1.35)

    # The mark of the product window: an open ring with a dot.
    c.path("M95 113A24 24 0 1 0 104 127", stroke=TEAL, sw=7)
    c.circle(101, 113, 7.5, fill=INK)
    c.text(62, 216, "Kinematics Engine", 63, 700, INK, tracking=-1.4)
    c.lines(64, 277, ["Plug in a machine. Point a webcam at it.", "It learns how its own body works."],
            size=29, leading=1.38, weight=400, fill="#414653")
    c.save("banner.svg")
