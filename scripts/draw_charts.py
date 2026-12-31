# /// script
# requires-python = ">=3.11"
# dependencies = ["fonttools", "brotli"]
# ///
"""Draws the charts of docs/images from the results in docs/trials.

    uv run scripts/draw_charts.py

Every number in a chart comes from the CSV files and the list of runs.
"""

import csv
import statistics
import sys
from pathlib import Path

sys.dont_write_bytecode = True
ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "docs" / "images" / "src"))

from canvas import Canvas  # noqa: E402
from tokens import DIM, INK, LINE, PANEL, TEAL, VIOLET  # noqa: E402

TRIALS = ROOT / "docs" / "trials"
JOINTS = 6
# The places of group A, the good places: direction, height, distance, lens view.
GOOD_PLACE = {"direction": (10, 35), "height": (20, 35), "distance": (1.7, 2.2), "view": (50, 65)}
# The number of webcams and the width of their pictures in pixels.
SETUPS = ((("1", "1920"), "1 webcam, 1920 x 1080", TEAL), (("2", "1920"), "2 webcams, 1920 x 1080", VIOLET),
          (("1", "1280"), "1 webcam, 1280 x 720", DIM))


def results(name):
    with open(TRIALS / name, newline="") as file:
        return list(csv.DictReader(file))


def good_place(run):
    return all(low <= float(run[key]) <= high for key, (low, high) in GOOD_PLACE.items())


def setup(run):
    return run["webcams"], run["picture_width"]


def heading(c, title):
    c.text(48, 72, title, 34, 700, INK, tracking=-0.5)


def learned_all(runs):
    return sum(int(r["known"]) == JOINTS for r in runs)


def share_bar(c, y, label, runs, color, count=learned_all):
    """One row: a label, a bar for the share of the runs that `count` counts, and the count in words."""
    done, all_runs = count(runs), len(runs)
    left, wide = 330, 600
    c.text(48, y + 31, label, 22, 500, INK)
    c.rect(left, y, wide, 46, r=8, fill=LINE)
    if done:
        c.rect(left, y, wide * done / all_runs, 46, r=8, fill=color)
    c.text(left + wide + 24, y + 32, f"{done} of {all_runs} runs", 24, 700, INK)


def exam_chart(runs):
    title = "Test runs in which the program learned the whole arm"
    groups = (("Webcam in a recommended position", True), ("Webcam in a random position", False))
    chosen = {(good, n): [r for r in runs if setup(r) == n and good_place(r) == good]
              for _, good in groups for n, _, _ in SETUPS}
    words = ". ".join(f"{name}: " + ", ".join(
        f"{label.lower()} {learned_all(chosen[good, n])} of {len(chosen[good, n])}" for n, label, _ in SETUPS)
        for name, good in groups)
    c = Canvas(1200, 690, title, words + ".")
    heading(c, title)
    for g, (name, good) in enumerate(groups):
        top = 108 + g * 286
        c.rect(24, top, 1152, 268, fill=PANEL)
        c.text(48, top + 44, name, 24, 700, INK)
        for i, (n, label, color) in enumerate(SETUPS):
            share_bar(c, top + 70 + i * 62, label, chosen[good, n], color)
    c.save("chart-exam.svg")


def accuracy_chart(runs):
    full = [r for r in runs if int(r["known"]) == JOINTS]
    middles = [statistics.median(float(r["axis_errors_deg"].split()[j]) for r in full) for j in range(JOINTS)]
    title = "Typical error of each joint's direction"
    names = {0: "Joint 1, at the base", JOINTS - 1: f"Joint {JOINTS}, at the tip"}
    c = Canvas(1200, 512, title, "Median error in degrees: " + ", ".join(f"{m:.2f}" for m in middles) + ".")
    heading(c, title)
    c.rect(24, 108, 1152, 386, fill=PANEL)
    left, wide = 330, 600
    for j, middle in enumerate(middles):
        y = 130 + j * 58
        c.text(48, y + 28, names.get(j, f"Joint {j + 1}"), 22, 500, INK)
        length = wide * middle / max(middles)
        c.rect(left, y, length, 40, r=8, fill=TEAL)
        c.text(left + length + 18, y + 29, f"{middle:.2f} degrees", 22, 700, INK)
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


def scene_chart(second, third, fourth):
    title = "Runs in which the program learned the whole arm, by background"
    panels = (
        ("First test", first_exam(), (("Tiled floor", "tiles"), ("Brick wall", "brick"),
                                      ("Changing screens", "screens"))),
        ("Second test", second, (("Speckled carpet", "carpet"), ("Moving curtain", "curtain"),
                                 ("Printed posters", "posters"))),
        ("Third test", third, (("Wall with tools", "workshop"), ("Windows with leaves", "windows"),
                               ("Wallpaper", "wallpaper"))),
        ("Fourth test", fourth, (("Bookshelves", "bookshelf"), ("Kitchen", "kitchen"),
                                 ("Moving plants", "plants"))),
    )
    words = ", ".join(f"{name.lower()} {learned_all(own)} of {len(own)}" for _, runs, rows in panels
                      for name, scene in rows for own in [[r for r in runs if r["scene"] == scene]])
    c = Canvas(1200, 118 + 286 * len(panels), title, words[0].upper() + words[1:] + ".")
    heading(c, title)
    for p, (name, runs, rows) in enumerate(panels):
        top = 108 + p * 286
        c.rect(24, top, 1152, 268, fill=PANEL)
        c.text(48, top + 44, name, 24, 700, INK)
        for i, (label, scene) in enumerate(rows):
            share_bar(c, top + 70 + i * 62, label, [r for r in runs if r["scene"] == scene], TEAL)
    c.save("chart-scenes.svg")


def webcam_chart(sixth):
    title = "Which webcams learn the whole arm?"
    large = results("large-picture-test-results.csv")
    mixed = results("two-different-webcams-results.csv")
    good = [r for r in sixth if good_place(r)]
    rows = (
        ("One small, 1280 x 720", [r for r in good if setup(r) == ("1", "1280")], DIM),
        ("One, 1920 x 1080", [r for r in good if setup(r) == ("1", "1920")], TEAL),
        ("One cheap 4K", [r for r in large if "soft" in r["picture"]], TEAL),
        ("One sharp 4K", [r for r in large if "sharp" in r["picture"]], TEAL),
        ("Two different ones", mixed, VIOLET),
        ("Two, 1920 x 1080", [r for r in good if setup(r) == ("2", "1920")], VIOLET),
    )
    words = ", ".join(f"{name.lower()} {learned_all(runs)} of {len(runs)}" for name, runs, _ in rows)
    c = Canvas(1200, 504, title, words[0].upper() + words[1:] + ".")
    heading(c, title)
    c.rect(24, 108, 1152, 378, fill=PANEL)
    for i, (name, runs, color) in enumerate(rows):
        share_bar(c, 124 + i * 59, name, runs, color)
    c.save("chart-webcams.svg")


def hand_chart():
    title = "Robot hand: runs that met every limit"
    runs = results("hand-tests-results.csv")
    names = ("First test", "Second test", "Third test", "Fourth test")
    groups = [(name, [r for r in runs if r["test"] == str(n)]) for n, name in enumerate(names, 1)]

    def good(own):
        return sum(r["meets_every_limit"] == "yes" for r in own)

    words = ", ".join(f"{name.lower()} {good(own)} of {len(own)}" for name, own in groups)
    c = Canvas(1200, 386, title, words[0].upper() + words[1:] + ".")
    heading(c, title)
    c.rect(24, 108, 1152, 260, fill=PANEL)
    for i, (name, own) in enumerate(groups):
        share_bar(c, 124 + i * 59, name, own, TEAL, good)
    c.save("chart-hand.svg")


def main():
    second, third, fourth, sixth = (results(f"scene-trial-exam-{n}-results.csv") for n in (2, 3, 4, 6))
    exam_chart(sixth)
    webcam_chart(sixth)
    hand_chart()
    accuracy_chart([r for r in sixth if setup(r) == ("1", "1920")])
    scene_chart(second, third, fourth)


if __name__ == "__main__":
    main()
