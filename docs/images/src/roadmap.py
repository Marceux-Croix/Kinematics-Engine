"""M0 to M10 and R1 as one path, with the status of each."""

from canvas import Canvas
from tokens import AMBER, AMBER_SOFT, DIM, FIELD, GREEN, GREEN_SOFT, INK, PANEL, VIOLET, VIOLET_SOFT, WHITE

# Change a status here, then run: uv run docs/images/src/build.py roadmap
# "Complete", "PARTIAL", "IN PROGRESS", or "" for work that has not started.
STATUS = {
    "M0": "Complete",
    "M1": "Complete",
    "M2": "PARTIAL",
    "M3": "Complete",
    "M3.1": "Complete",
    "M4": "PARTIAL",
    "M5": "PARTIAL",
    "M6": "Complete",
    "M7": "",
    "M8": "",
    "M9": "",
    "M10": "",
    "R1": "",
}

NAMES = {
    "M0": ["Feasibility", "learn an arm from video"],
    "M1": ["First demo", "learn an arm and move it"],
    "M2": ["Accurate learning", "small errors, no settings"],
    "M3": ["Limits and driving", "never hit an end or itself"],
    "M3.1": ["Routines", "saved steps, teach by hand"],
    "M4": ["Other machines", "add-ons for other motors"],
    "M5": ["Linkages", "joints without a motor"],
    "M6": ["Robot hand", "16 motors, four fingers"],
    "M7": ["Tendon hand", "fingers pulled by cables"],
    "M8": ["Find objects", "pick up and place them"],
    "M9": ["Learn by watching", "copy a person's task"],
    "M10": ["Legged robot", "learn the legs, then walk"],
    "R1": ["Real robot", "real motors and webcams"],
}

# tag color, tag background, dot and line color
LOOK = {
    "Complete": (GREEN, GREEN_SOFT, GREEN),
    "PARTIAL": (AMBER, AMBER_SOFT, AMBER),
    "IN PROGRESS": (VIOLET, VIOLET_SOFT, VIOLET),
    "": (DIM, PANEL, FIELD),
}

SHOWN = {"Complete": "Done", "PARTIAL": "Partly done", "IN PROGRESS": "In progress", "": "Not started"}
CARD_W, GAP, PER_ROW = 268, 26, 4


def place(i):
    """The top left corner of a card. The path runs right, then left, then right."""
    row, column = divmod(i, PER_ROW)
    if row % 2:
        column = PER_ROW - 1 - column
    return 25 + column * (CARD_W + GAP), 24 + row * 206


def milestone(c, i, key):
    status = STATUS[key]
    ink, soft, line = LOOK[status]
    x, y = place(i)
    c.rect(x, y, CARD_W, 144, fill=WHITE, stroke=line if status else FIELD, sw=2,
           extra="" if status else 'stroke-dasharray="6 6"')
    c.text(x + 20, y + 44, key, 30, 700, INK if status else DIM, tracking=-0.3)
    c.pill(x + CARD_W - 14, y + 33, SHOWN[status], soft, ink, 17, anchor="end")
    name, note = NAMES[key]
    c.text(x + 20, y + 90, name, 21, 700, INK if status else DIM)
    c.text(x + 20, y + 119, note, 18, 400, DIM)


def path(c):
    keys = list(STATUS)
    for i in range(len(keys) - 1):
        (x1, y1), (x2, y2) = place(i), place(i + 1)
        color = LOOK[STATUS[keys[i + 1]]][2]
        dash = "" if STATUS[keys[i + 1]] else 'stroke-dasharray="6 7"'
        if y1 == y2:
            a, b = sorted((x1, x2))
            c.line(a + CARD_W, y1 + 72, b, y1 + 72, color, 5, dash)
        else:
            c.line(x1 + CARD_W / 2, y1 + 144, x2 + CARD_W / 2, y2, color, 5, dash)


def build():
    keys = list(STATUS)
    c = Canvas(1200, 810, "Roadmap", "Milestones M0 to M10 and R1. " + "; ".join(f"{k}: {STATUS[k] or 'not started'}" for k in keys))
    path(c)
    for i, key in enumerate(keys):
        milestone(c, i, key)
    c.save("roadmap.svg")
