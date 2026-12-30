"""A small part in three dimensions, as a camera sees it after the part turns."""

from math import cos, radians, sin

HEIGHT = radians(24)  # the camera looks down by this angle
AWAY = 6.0

BOXES = [((-1.25, 1.0), (0.0, 0.46), (-0.32, 0.32)), ((0.45, 1.0), (0.46, 1.45), (-0.32, 0.32))]
# Places on the surface that the camera follows: (place, the way the surface faces).
MARKS = [
    ((-0.9, 0.23, 0.32), (0, 0, 1)), ((-0.25, 0.23, 0.32), (0, 0, 1)), ((0.72, 0.95, 0.32), (0, 0, 1)),
    ((-0.6, 0.46, 0.0), (0, 1, 0)), ((0.72, 1.45, 0.0), (0, 1, 0)), ((-1.25, 0.23, 0.0), (-1, 0, 0)),
    ((1.0, 0.95, 0.0), (1, 0, 0)), ((0.45, 0.95, 0.0), (-1, 0, 0)),
]


def turned(p, angle):
    x, y, z = p
    a = radians(angle)
    return (x * cos(a) + z * sin(a), y, -x * sin(a) + z * cos(a))


def seen(p):
    """The place in the picture (right, down) of a place in the world, with its depth."""
    x, y, z = p
    y -= 0.55
    down = y * cos(HEIGHT) - z * sin(HEIGHT)
    depth = y * sin(HEIGHT) + z * cos(HEIGHT)
    scale = AWAY / (AWAY - depth)
    return (x * scale, -down * scale), depth


def faces_camera(normal, place):
    n = turned(normal, 0)
    eye = (0, 0.55 + AWAY * sin(HEIGHT), AWAY * cos(HEIGHT))
    return sum(n[i] * (eye[i] - place[i]) for i in range(3)) > 0


def view(angle):
    """Faces (corners in the picture, shade) and marks of the part turned by an angle."""
    faces = []
    for box in BOXES:
        for axis in range(3):
            for side in (0, 1):
                u, v = [i for i in range(3) if i != axis]
                corners = []
                for a, b in ((0, 0), (1, 0), (1, 1), (0, 1)):
                    p = [0.0, 0.0, 0.0]
                    p[axis], p[u], p[v] = box[axis][side], box[u][a], box[v][b]
                    corners.append(turned(p, angle))
                normal = [0, 0, 0]
                normal[axis] = 1 if side else -1
                normal = turned(normal, angle)
                middle = [sum(c[i] for c in corners) / 4 for i in range(3)]
                if faces_camera(normal, middle):
                    shade = "#e9ebef" if axis == 1 else ("#c3c8d1" if axis == 2 else "#9aa1ae")
                    faces.append(([seen(c)[0] for c in corners], shade))
    marks = [seen(turned(p, angle))[0] for p, n in MARKS if faces_camera(turned(n, angle), turned(p, angle))]
    return faces, marks
