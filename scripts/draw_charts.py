# /// script
# requires-python = ">=3.11"
# dependencies = ["fonttools", "brotli"]
# ///
"""Draws the charts of docs/images from the results in docs/trials.

    uv run scripts/draw_charts.py

Every number in a chart comes from the CSV files and the list of runs.
"""

import csv
import math
import random
import statistics
import sys
from pathlib import Path

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "docs" / "images" / "src"))

from canvas import Canvas  # noqa: E402
from tokens import DIM, FIELD, INK, LINE, PANEL, TEAL, VIOLET, WHITE  # noqa: E402

TRIALS = ROOT / "docs" / "trials"
JOINTS = 6
# The places of group A, the good places: direction, height, distance, lens view.
GOOD_PLACE = {"direction": (10, 35), "height": (20, 35), "distance": (1.7, 2.2), "view": (50, 65)}
SETUPS = (("1", "One webcam", TEAL), ("2", "Two webcams", VIOLET))


def results(name):
    with open(TRIALS / name, newline="") as file:
        return list(csv.DictReader(file))


def good_place(run):
    return all(low <= float(run[key]) <= high for key, (low, high) in GOOD_PLACE.items())


def heading(c, title):
    c.text(48, 72, title, 36, 700, INK, tracking=-0.6)


def exam_chart(runs):
    size = sum(r["webcams"] == "1" and good_place(r) for r in runs)
    title = "Joints learned in each test run"
    counts = ", ".join(f"{label.lower()}: {sum(int(r['known']) == JOINTS for r in runs if r['webcams'] == n)} of "
                       f"{sum(r['webcams'] == n for r in runs)} runs learned all six joints" for n, label, _ in SETUPS)
    c = Canvas(1200, 696, title, f"Two rows of columns. Each column has six blocks, one for each joint. {counts}.")
    heading(c, title)
    for row, (n, label, color) in enumerate(SETUPS):
        top = 110 + row * 290
        c.rect(24, top, 1152, 272, fill=PANEL)
        c.text(48, top + 40, label, 25, 700, color)
        ordered = sorted((r for r in runs if r["webcams"] == n), key=lambda r: (not good_place(r), int(r["seed"])))
        for i, run in enumerate(ordered):
            x = 56 + i * 54 + (28 if i >= size else 0)
            known = int(run["known"])
            for joint in range(JOINTS):
                y = top + 192 - joint * 25
                filled = joint < known
                c.rect(x, y, 40, 20, r=4, fill=color if filled else WHITE, stroke="none" if filled else FIELD,
                       sw=1.4)
        edge = 56 + size * 54 + 7
        c.line(edge, top + 62, edge, top + 254, FIELD, 1.5, 'stroke-dasharray="4 6"')
        c.text((56 + edge) / 2, top + 246, "recommended camera positions", 19, 500, INK, "middle")
        c.text((edge + 1152) / 2, top + 246, "random camera positions", 19, 500, INK, "middle")
    c.save("chart-exam.svg")


def accuracy_chart(runs):
    full = [r for r in runs if int(r["known"]) == JOINTS]
    errors = [[(float(r["axis_errors_deg"].split()[j]), r["webcams"]) for r in full] for j in range(JOINTS)]
    middles = [statistics.median(e for e, _ in joint) for joint in errors]
    title = "Error of each joint's direction, in degrees"
    c = Canvas(1200, 700, title, "Median error for each joint, in degrees: " + ", ".join(f"{m:.2f}" for m in middles))
    heading(c, title)

    low, high = 0.01, 5.0
    top, bottom, left, step = 150, 610, 140, 170

    def place(value):
        value = min(max(value, low), high)
        return bottom - (math.log10(value) - math.log10(low)) / (math.log10(high) - math.log10(low)) * (bottom - top)

    for value in (0.01, 0.1, 1, 5):
        y = place(value)
        c.line(left, y, left + step * JOINTS, y, LINE, 1.5)
        c.text(left - 16, y + 6, f"{value:g}°", 19, 400, DIM, "end")
    jitter = random.Random(1)
    for j, joint in enumerate(errors):
        middle = left + step * (j + 0.5)
        for error, setup in joint:
            color, side = (TEAL, -23) if setup == "1" else (VIOLET, 23)
            c.circle(middle + side + jitter.uniform(-15, 15), place(error), 5.5, fill=color, extra='opacity="0.62"')
        y = place(middles[j])
        c.line(middle - 52, y, middle + 52, y, WHITE, 9)
        c.line(middle - 52, y, middle + 52, y, INK, 4.5)
        name = {0: "Joint 1 (base)", JOINTS - 1: f"Joint {JOINTS} (tip)"}.get(j, f"Joint {j + 1}")
        c.text(middle, bottom + 36, name, 21, 700, INK, "middle")
        c.text(middle, bottom + 64, f"{middles[j]:.2f}°", 19, 400, DIM, "middle")
    x = 48
    for _, label, color in SETUPS:
        c.circle(x + 7, 110, 7, fill=color)
        x += 22 + c.text(x + 22, 117, label, 19, 500, color) + 34
    c.line(x, 110, x + 30, 110, INK, 4.5)
    c.text(x + 40, 117, "median", 19, 500, INK)
    c.save("chart-accuracy.svg")


def first_exam():
    """The runs of the first exam, with a run that did not end as one that knows nothing."""
    runs = results("scene-trial-exam-results.csv")
    seen = {r["seed"] for r in runs}
    for line in (TRIALS / "scene-trial-exam-runs.txt").read_text().splitlines():
        words = line.split()
        if words and words[-1] not in seen:
            runs.append({"scene": words[1], "seed": words[-1], "known": "0"})
    return sorted(runs, key=lambda r: int(r["seed"]))


def tile(c, x, y, run):
    known = int(run["known"])
    full = known == JOINTS
    fill = TEAL if full else ("#cfe4ea" if known else WHITE)
    c.rect(x, y, 58, 46, r=8, fill=fill, stroke="none" if known else FIELD, sw=2)
    c.text(x + 29, y + 31, str(known), 22, 700, WHITE if full else (INK if known else DIM), "middle")


def scene_row(c, y, label, runs):
    c.text(48, y + 30, label, 21, 700, INK)
    for i, run in enumerate(runs):
        tile(c, 370 + i * 68, y, run)


def scene_chart(second):
    first = first_exam()
    title = "Joints learned, by background"
    c = Canvas(1200, 772, title, "Number of joints learned, of six, in every run of both tests, by background.")
    heading(c, title)
    y = 110
    c.rect(24, y, 1152, 256, fill=PANEL)
    c.text(48, y + 40, "First test, one webcam", 24, 700, INK)
    names = {"brick": "Brick wall", "tiles": "Tiles", "screens": "Changing screens", "carpet": "Carpet",
             "posters": "Posters", "curtain": "Moving curtain"}
    for i, scene in enumerate(("brick", "tiles", "screens")):
        scene_row(c, y + 60 + i * 62, names[scene], [r for r in first if r["scene"] == scene])
    y = 384
    c.rect(24, y, 1152, 370, fill=PANEL)
    c.text(48, y + 40, "Second test", 24, 700, INK)
    for i, scene in enumerate(("carpet", "posters", "curtain")):
        for k, (n, label, _) in enumerate(SETUPS):
            row = y + 58 + i * 102 + k * 50
            runs = sorted((r for r in second if r["scene"] == scene and r["webcams"] == n),
                          key=lambda r: int(r["seed"]))
            c.text(222, row + 30, label.lower(), 19, 400, DIM)
            scene_row(c, row, names[scene] if k == 0 else "", runs)
    c.save("chart-scenes.svg")


def main():
    second = results("scene-trial-exam-2-results.csv")
    exam_chart(second)
    accuracy_chart(second)
    scene_chart(second)


if __name__ == "__main__":
    main()
