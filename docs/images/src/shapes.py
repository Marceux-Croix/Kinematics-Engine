"""Shapes that several pictures share: machine parts, the skeleton, cameras, arrows."""

from math import atan2, cos, degrees, hypot, pi, radians, sin

from tokens import BONE, BONE_EDGE, DIM, INK, TEAL, VIOLET, WHITE

SHADES = {
    "light": ("#f4f5f7", "#d3d7de", "#9aa1ae"),
    "dark": ("#565c6a", "#343945", "#20242e"),
    "teal": ("#4f9fb4", "#1d7d98", "#0b5568"),
    "amber": ("#f2c46b", "#d99a2b", "#9a6a14"),
}


def tube(c, a, b, wide, narrow=None, shade="light"):
    """A rounded part from a to b, lit from the upper left."""
    narrow = narrow or wide
    (x1, y1), (x2, y2) = a, b
    angle = atan2(y2 - y1, x2 - x1)
    nx, ny = -sin(angle), cos(angle)
    if ny > 0 or (ny == 0 and nx > 0):
        nx, ny = -nx, -ny
    top, mid, edge = SHADES[shade]
    key = f"s{len(c.defs)}"
    half = max(wide, narrow) / 2
    mx, my = (x1 + x2) / 2, (y1 + y2) / 2
    c.defs.append(
        f'<linearGradient id="{key}" gradientUnits="userSpaceOnUse" x1="{mx + nx * half:.1f}" '
        f'y1="{my + ny * half:.1f}" x2="{mx - nx * half:.1f}" y2="{my - ny * half:.1f}">'
        f'<stop offset="0" stop-color="{mid}"/><stop offset=".25" stop-color="{top}"/>'
        f'<stop offset="1" stop-color="{edge}"/></linearGradient>'
    )
    ux, uy = -sin(angle), cos(angle)
    r1, r2 = wide / 2, narrow / 2
    c.path(
        f"M{x1 + ux * r1:.1f} {y1 + uy * r1:.1f}L{x2 + ux * r2:.1f} {y2 + uy * r2:.1f}"
        f"A{r2:g} {r2:g} 0 0 0 {x2 - ux * r2:.1f} {y2 - uy * r2:.1f}"
        f"L{x1 - ux * r1:.1f} {y1 - uy * r1:.1f}A{r1:g} {r1:g} 0 0 0 "
        f"{x1 + ux * r1:.1f} {y1 + uy * r1:.1f}Z",
        fill=f"url(#{key})",
    )


def hub(c, p, r, shade="light"):
    """The round housing of a joint, seen along its axis."""
    top, mid, edge = SHADES[shade]
    c.circle(*p, r, fill=mid, stroke=edge, sw=1)
    c.circle(*p, r * 0.68, fill=top)
    c.circle(*p, r * 0.68, fill="none", stroke=edge, sw=0.8)


def skeleton(c, points, scale=1.0, classes=None):
    """The line that the window draws over a picture: light blue, round joints, dark outline."""
    d = "M" + "L".join(f"{x:.1f} {y:.1f}" for x, y in points)
    extra = f'class="{classes}" pathLength="1"' if classes else ""
    c.path(d, stroke=BONE_EDGE, sw=8.5 * scale, extra=extra)
    c.path(d, stroke=BONE, sw=4.5 * scale, extra=extra)


def joint_dot(c, p, scale=1.0, extra=""):
    c.circle(*p, 8 * scale, fill=WHITE, stroke=BONE_EDGE, sw=2.4 * scale, extra=extra)
    c.circle(*p, 3.6 * scale, fill=BONE, extra=extra)


def point_mark(c, p, r=4.5, fill=VIOLET):
    """A point that the program follows."""
    c.circle(*p, r, fill=fill, stroke=WHITE, sw=1.6)


def ground(c, x, y, rx, ry, opacity=0.09):
    c.add(f'<ellipse cx="{x:g}" cy="{y:g}" rx="{rx:g}" ry="{ry:g}" fill="{INK}" opacity="{opacity}"/>')


def arrow_head(c, tip, angle, size=11, color=DIM):
    x, y = tip
    wing = [
        (x - size * cos(angle + s * 0.45), y - size * sin(angle + s * 0.45)) for s in (-1, 1)
    ]
    c.path(f"M{x:.1f} {y:.1f}L{wing[0][0]:.1f} {wing[0][1]:.1f}L{wing[1][0]:.1f} {wing[1][1]:.1f}Z",
           fill=color, stroke=color, sw=1.5)


def arrow(c, a, b, color=DIM, sw=2.2, size=11, extra=""):
    angle = atan2(b[1] - a[1], b[0] - a[0])
    c.line(*a, b[0] - size * 0.6 * cos(angle), b[1] - size * 0.6 * sin(angle), color, sw, extra)
    arrow_head(c, b, angle, size, color)


def turn(c, center, r, start, end, color=VIOLET, sw=2.6, size=10):
    """A curved arrow for a turn. Angles in degrees, clockwise on the screen."""
    x, y = center
    a, b = radians(start), radians(end)
    way = 1 if end > start else -1
    stop = b - way * size * 0.6 / r
    large = 1 if abs(end - start) > 180 else 0
    c.path(
        f"M{x + r * cos(a):.1f} {y + r * sin(a):.1f}A{r:g} {r:g} 0 {large} {1 if way > 0 else 0} "
        f"{x + r * cos(stop):.1f} {y + r * sin(stop):.1f}",
        stroke=color, sw=sw,
    )
    arrow_head(c, (x + r * cos(b), y + r * sin(b)), b + way * pi / 2, size, color)


def camera(c, p, look_at, scale=1.0, color=INK):
    """A small webcam at p that looks at a place."""
    angle = degrees(atan2(look_at[1] - p[1], look_at[0] - p[0]))
    c.add(f'<g transform="translate({p[0]:.1f} {p[1]:.1f}) rotate({angle:.1f}) scale({scale:g})">'
          f'<rect x="-20" y="-14" width="30" height="28" rx="8" fill="{color}"/>'
          f'<path d="M9 -7L19 -11V11L9 7Z" fill="{color}"/>'
          f'<circle cx="-9" cy="0" r="4" fill="{BONE}"/></g>')


def cone(c, p, look_at, spread=17, reach=None, color=TEAL, opacity=0.08):
    """The part of the scene that a camera sees."""
    dx, dy = look_at[0] - p[0], look_at[1] - p[1]
    angle = atan2(dy, dx)
    reach = reach or hypot(dx, dy) * 1.25
    ends = [(p[0] + reach * cos(angle + s * radians(spread)), p[1] + reach * sin(angle + s * radians(spread)))
            for s in (-1, 1)]
    c.path(f"M{p[0]:.1f} {p[1]:.1f}L{ends[0][0]:.1f} {ends[0][1]:.1f}L{ends[1][0]:.1f} {ends[1][1]:.1f}Z",
           fill=color, extra=f'opacity="{opacity}"')
    for end in ends:
        c.line(*p, *end, color, 1.2, 'opacity="0.35"')
