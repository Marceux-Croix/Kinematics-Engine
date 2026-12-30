"""One small process is the only way to the motors, with its limits."""

from canvas import Canvas
from shapes import arrow, hub
from tokens import DIM, INK, PANEL, STOP, TEAL, WHITE

# The hard limits of crates/safety/src/limits.rs.
LIMITS = [
    ("Speed", "57 degrees per second at most"),
    ("Force", "80% of full force at most"),
    ("Goal", "34 degrees ahead at most"),
    ("Load", "stops when it pushes too hard"),
    ("Temperature", "stops above 60 °C"),
    ("Lost connection", "stops after 0.1 seconds"),
]
ASKERS = [
    ("Window", "in the browser"),
    ("Command line", "typed commands"),
    ("Learning", "small test moves"),
    ("Plugins", "add-ons"),
]


def askers(c):
    for i, (name, what) in enumerate(ASKERS):
        y = 82 + i * 92
        c.rect(48, y, 250, 72, fill=PANEL)
        c.text(70, y + 32, name, 22, 700, INK)
        c.text(70, y + 57, what, 18, 400, DIM)
        arrow(c, (304, y + 36), (392, 262 + (i - 1.5) * 42), "#9aa1ae", 2.2, 11)


def gate(c):
    c.rect(398, 24, 420, 472, r=18, fill=WHITE, stroke=TEAL, sw=3.5)
    c.text(608, 76, "Safety process", 30, 700, INK, "middle", -0.3)
    for i, (name, limit) in enumerate(LIMITS):
        y = 106 + i * 48
        c.line(424, y, 792, y)
        c.text(424, y + 30, name, 20, 700, INK)
        c.text(792, y + 30, limit, 20, 400, "#414653", "end")
    c.rect(424, 414, 368, 60, r=30, fill=STOP)
    c.text(558, 452, "Stop", 25, 700, WHITE, "middle")
    c.rect(606, 430, 82, 28, r=6, fill="none", stroke="#ffffff", sw=1.2)
    c.text(647, 450, "space", 17, 500, WHITE, "middle")


def motors(c):
    c.text(1152, 60, "Motors", 23, 700, DIM, "end")
    arrow(c, (824, 262), (912, 262), TEAL, 6, 18)
    c.rect(920, 82, 232, 348, fill=PANEL)
    for i in range(6):
        x, y = 978 + (i % 2) * 116, 140 + (i // 2) * 100
        hub(c, (x, y), 34, "light")
        c.circle(x, y, 8, fill=INK)
        c.line(x, y, x + 15, y - 15, INK, 4)


def build():
    c = Canvas(
        1200, 520, "Safety process",
        "The window, the command line, the learning and the plugins send requests to the safety process. Only the "
        "safety process moves the motors. It limits speed and force, and it stops the machine on high load, heat or a lost connection.",
    )
    askers(c)
    gate(c)
    motors(c)
    c.save("safety.svg")
