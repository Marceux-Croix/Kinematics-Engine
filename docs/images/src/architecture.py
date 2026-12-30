"""The processes and the crates of ARCHITECTURE.md, grouped by job."""

from canvas import Canvas
from shapes import arrow
from tokens import DIM, INK, PANEL, TEAL, TEAL_SOFT, VIOLET, VIOLET_SOFT, WHITE

# job, color of its tag, soft color, (crate, two short lines)
JOBS = [
    ("See", VIOLET, VIOLET_SOFT, [
        ("vision", "tracks points from", "picture to picture"),
        ("neural", "finds points with a", "neural network"),
    ]),
    ("Learn", TEAL, TEAL_SOFT, [
        ("learner", "chooses the", "learning moves"),
        ("estimator", "calculates joints and", "camera positions"),
        ("mechanism", "stores the model", "of the machine"),
    ]),
    ("Move", TEAL, TEAL_SOFT, [
        ("motion", "plans moves without", "collisions"),
        ("sequence", "saves and plays", "routines"),
        ("control", "steers the motors", "50 times a second"),
    ]),
    ("Connect", VIOLET, VIOLET_SOFT, [
        ("workbench", "runs everything and", "serves the window"),
        ("protocol", "defines commands", "and replies"),
        ("plugins", "loads add-ons", ""),
        ("session-log", "records each", "session"),
    ]),
]


def process(c, x, y, w, h, name, stroke):
    c.rect(x, y, w, h, r=18, fill=WHITE, stroke=stroke, sw=2.5)
    c.text(x + 24, y + 42, name, 26, 700, INK, tracking=-0.2)


def box(c, x, y, w, name, lines, h=64, fill=PANEL):
    c.rect(x, y, w, h, fill=fill)
    c.text(x + 18, y + 28, name, 22, 700, INK)
    c.lines(x + 18, y + 52, lines, size=18, leading=1.3, fill=DIM)


def build():
    c = Canvas(
        1200, 1008, "Architecture",
        "The window, the command line and plugins send commands to the workbench. The workbench contains the parts that "
        "see, learn, move and connect. It sends motor commands to the safety process, which is the only one that reaches the "
        "motors, outputs and sensors. Pictures go from the cameras to the workbench.",
    )
    for x, name, note in ((48, "Window", "a page in the browser"), (424, "Command line", "the arm program"),
                          (800, "Helper plugins", "separate programs")):
        box(c, x, 24, 352, name, [note], h=72)
    for x in (224, 600, 976):
        arrow(c, (x, 102), (x, 148), "#9aa1ae")

    process(c, 24, 156, 1152, 508, "Workbench", TEAL)
    for i, (job, color, soft, crates) in enumerate(JOBS):
        x = 44 + i * 280
        c.pill(x, 232, job, soft, color, 19, weight=700)
        for k, (name, first, second) in enumerate(crates):
            box(c, x, 260 + k * 98, 272, name, [first, second] if second else [first], h=90)

    arrow(c, (600, 668), (600, 732), TEAL, 4, 15)
    c.text(620, 706, "motor commands", 19, 500, TEAL)
    process(c, 320, 740, 856, 112, "Safety process", TEAL)
    c.text(344, 826, "checks each command and stops the machine on a fault", 20, 400, DIM)

    arrow(c, (748, 856), (748, 908), TEAL, 4, 15)
    for x, name in ((48, "Cameras"), (328, "Motors"), (608, "Pumps and heaters"), (888, "Sensors")):
        c.rect(x, 916, 264, 60, r=10, fill=PANEL)
        c.text(x + 132, 953, name, 21, 500, INK, "middle")
    # Pictures go from the camera to the workbench without the safety process.
    arrow(c, (180, 912), (180, 670), VIOLET, 3, 13)
    c.text(196, 706, "pictures", 19, 500, VIOLET)
    c.save("architecture.svg")
