"""Where to put the webcam, seen from the side."""

from math import cos, radians, sin

from canvas import Canvas
from machines import arm
from tokens import DIM, GREEN, GREEN_SOFT, INK, STOP

FLOOR = 440
ROBOT = 210
LENGTH = 270  # one robot length in the picture


def poly(c, corners, fill):
    c.path("M" + "L".join(f"{x:.1f} {y:.1f}" for x, y in corners) + "Z", fill=fill)


def webcam(c, x, y, tilt, color):
    """A webcam that looks to the left and down by `tilt` degrees."""
    ahead = (-cos(radians(tilt)), sin(radians(tilt)))
    side = (-ahead[1], ahead[0])

    def at(forward, across):
        return (x + ahead[0] * forward + side[0] * across, y + ahead[1] * forward + side[1] * across)

    poly(c, [at(-22, -17), at(18, -17), at(18, 17), at(-22, 17)], fill=color)
    c.circle(*at(22, 0), 11, fill=INK)


def build():
    c = Canvas(
        1200, 520, "Where to put the webcam",
        "A robot seen from the side. A good webcam stands at most two robot lengths away and looks down at the robot. "
        "A webcam at table height or farther away learns fewer joints.",
    )
    aim = (ROBOT, FLOOR - 120)
    reach = 2 * LENGTH
    high, low = radians(35), radians(20)
    near = 0.5 * reach
    poly(
        c,
        [
            (aim[0] + near * cos(low), aim[1] - near * sin(low)),
            (aim[0] + reach * cos(low), aim[1] - reach * sin(low)),
            (aim[0] + reach * cos(high), aim[1] - reach * sin(high)),
            (aim[0] + near * cos(high), aim[1] - near * sin(high)),
        ],
        fill=GREEN_SOFT,
    )
    c.line(48, FLOOR, 1152, FLOOR, "#9aa1ae", 2.5)
    arm(c, (ROBOT, FLOOR), 1.0)
    good = (aim[0] + 0.86 * reach * cos(radians(27)), aim[1] - 0.86 * reach * sin(radians(27)))
    webcam(c, *good, 27, GREEN)
    c.text(770, 92, "Good", 28, 700, GREEN)
    c.text(770, 124, "Higher than the robot, looking down,", 20, 400, DIM)
    c.text(770, 150, "at most two robot lengths away", 20, 400, DIM)
    webcam(c, 640, FLOOR - 22, 0, STOP)
    c.text(610, FLOOR - 86, "Too low", 24, 700, STOP)
    c.text(610, FLOOR - 58, "at the height of the table", 18, 400, DIM)
    webcam(c, 1070, 262, 12, STOP)
    c.text(1152, 322, "Too far away", 24, 700, STOP, "end")
    c.line(ROBOT, FLOOR + 26, ROBOT + reach, FLOOR + 26, INK, 2.5)
    for x in (ROBOT, ROBOT + LENGTH, ROBOT + reach):
        c.line(x, FLOOR + 17, x, FLOOR + 35, INK, 2.5)
    c.text(ROBOT + LENGTH, FLOOR + 62, "two robot lengths", 20, 500, INK, "middle")
    c.save("webcam-place.svg")
