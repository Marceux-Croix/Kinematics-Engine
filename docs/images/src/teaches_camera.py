"""The key idea: a known turn before a still camera tells as much as a camera that moves around."""

from canvas import Canvas
from projection import turned, view
from shapes import arrow, camera, point_mark, turn
from tokens import INK, PANEL, TEAL, VIOLET, WHITE

TURNS = (-32, 0, 32)


def plan(c, center, angle, size=62, opacity=1.0, fill="#c3c8d1"):
    """The part seen from above, turned by an angle."""
    def outline(x0, x1):
        pts = [turned((x, 0, z), angle) for x, z in ((x0, -0.32), (x1, -0.32), (x1, 0.32), (x0, 0.32))]
        return "M" + "L".join(f"{center[0] + p[0] * size:.1f} {center[1] + p[2] * size:.1f}" for p in pts) + "Z"

    c.add(f'<g opacity="{opacity}">')
    c.path(outline(-1.25, 1.0), fill=fill, stroke="#7c8391", sw=1.4)
    c.path(outline(0.45, 1.0), fill="#eef0f3", stroke="#7c8391", sw=1.4)
    c.add("</g>")


def picture(c, x, y, w, h, angle):
    """What the camera sees."""
    c.rect(x, y, w, h, r=10, fill="#eceef1", stroke="#c9cedc")
    scale = w / 3.6
    place = lambda p: (x + w / 2 + p[0] * scale + 6, y + h / 2 + 10 + p[1] * scale)
    faces, marks = view(angle)
    for corners, shade in faces:
        d = "M" + "L".join("{:.1f} {:.1f}".format(*place(p)) for p in corners) + "Z"
        c.path(d, fill=shade, stroke="#6b7280", sw=1.2)
    for p in marks:
        point_mark(c, place(p), 5.5)


def moving_camera(c, x, y):
    center = (x + 280, y + 214)
    c.circle(*center, 172, fill="none", stroke="#d8dbe2", sw=1.5, extra='stroke-dasharray="3 7"')
    plan(c, center, 0)
    for angle in TURNS:
        p = turned((0, 0, 172), -angle)
        place = (center[0] + p[0], center[1] + p[2])
        c.add(f'<g opacity="{1 if angle == 0 else 0.35}">')
        camera(c, place, center, 1.2)
        c.add("</g>")
    turn(c, center, 208, 58, 122, TEAL, 3, 13)


def moving_part(c, x, y):
    center = (x + 280, y + 214)
    for angle in (TURNS[0], TURNS[2]):
        plan(c, center, angle, opacity=0.32)
    plan(c, center, 0)
    c.circle(*center, 17, fill=WHITE, stroke=VIOLET, sw=3)
    c.circle(*center, 5, fill=VIOLET)
    turn(c, center, 108, 34, -34, VIOLET, 3, 13)
    c.text(center[0] + 122, center[1] + 6, "32°", 20, 500, VIOLET)
    camera(c, (center[0], center[1] + 172), center, 1.2)


def build():
    c = Canvas(
        1200, 774, "The arm teaches the camera",
        "A camera that moves around a still part and a still camera before a part that turns by a known "
        "angle get the same pictures. So the program needs no camera calibration step.",
    )
    for x, title, draw in (
        (24, "The camera moves around the part", moving_camera),
        (612, "The part turns in front of the camera", moving_part),
    ):
        c.rect(x, 24, 564, 480, fill=PANEL)
        c.text(x + 28, 72, title, 27, 700, INK, tracking=-0.3)
        draw(c, x, 66)
    c.circle(600, 280, 28, fill=INK)
    for dy in (-7, 7):
        c.line(587, 280 + dy, 613, 280 + dy, WHITE, 4.5)

    c.text(600, 558, "What the camera sees in both cases", 25, 700, INK, "middle")
    for i, angle in enumerate(TURNS):
        picture(c, 168 + i * 296, 582, 272, 164, angle)
    c.save("arm-teaches-camera.svg")
