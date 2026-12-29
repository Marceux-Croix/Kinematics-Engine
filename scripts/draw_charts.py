# /// script
# requires-python = ">=3.11"
# dependencies = ["fonttools", "brotli"]
# ///
"""Draws the charts of docs/images from the results in docs/trials.

    uv run scripts/draw_charts.py

Every number in a chart comes from the CSV files and the list of runs. The limits
are those of docs/trials/scene-trial-exam-2.md.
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
from tokens import AMBER, AMBER_SOFT, DIM, FIELD, GREEN, GREEN_SOFT, INK, LINE, PANEL, TEAL, VIOLET, WHITE  # noqa: E402

TRIALS = ROOT / "docs" / "trials"
JOINTS = 6
MARK_RUNS = 8  # all six joints known in at least this many runs of group A
MARK_ERROR = 0.5  # degrees, middle axis error
# The places of group A, the good places: direction, height, distance, lens view.
GOOD_PLACE = {"direction": (10, 35), "height": (20, 35), "distance": (1.7, 2.2), "view": (50, 65)}
SETUPS = (("1", "One webcam", TEAL), ("2", "Two webcams", VIOLET))


def results(name):
    with open(TRIALS / name, newline="") as file:
        return list(csv.DictReader(file))


def good_place(run):
    return all(low <= float(run[key]) <= high for key, (low, high) in GOOD_PLACE.items())


def heading(c, title, *notes):
    c.text(48, 72, title, 36, 700, INK, tracking=-0.6)
    for i, note in enumerate(notes):
        c.text(48, 110 + i * 30, note, 20, 400, DIM)


def exam_chart(runs):
    good = {n: [r for r in runs if r["webcams"] == n and good_place(r)] for n, _, _ in SETUPS}
    full = {n: sum(int(r["known"]) == JOINTS for r in group) for n, group in good.items()}
    wrong = sum(int(r["misled"]) for r in runs)
    size = len(good["1"])
    if full["1"] == full["2"] == MARK_RUNS:
        title = f"From good places, {MARK_RUNS} of {size} runs know all six joints: just the mark"
    else:
        title = f"All six joints known from good places: {full['1']} and {full['2']} of {size} runs"
    c = Canvas(1200, 836, title, f"Second exam on simulated arms. {len(runs)} runs; {wrong} joints called known "
               "that are wrong by more than 5 degrees.")
    heading(c, title, f"Second exam, simulated arms and webcams. Each column is one run, each filled block one joint "
            "known.", f"Joints called known that are wrong by more than 5°, in all {len(runs)} runs: {wrong}.")
    for row, (n, label, color) in enumerate(SETUPS):
        top = 180 + row * 318
        c.rect(24, top, 1152, 298, fill=PANEL)
        c.text(48, top + 42, label, 25, 700, color)
        ordered = sorted((r for r in runs if r["webcams"] == n), key=lambda r: (not good_place(r), int(r["seed"])))
        for i, run in enumerate(ordered):
            x = 56 + i * 54 + (28 if i >= size else 0)
            known = int(run["known"])
            for joint in range(JOINTS):
                y = top + 222 - joint * 25
                filled = joint < known
                c.rect(x, y, 40, 20, r=4, fill=color if filled else WHITE, stroke="none" if filled else FIELD,
                       sw=1.4)
            c.text(x + 20, top + 270, run["seed"], 17, 400, DIM, "middle")
            if "camera moves" in run["problem"]:
                c.text(x + 20, top + 90, "stop", 17, 700, AMBER, "middle")
        edge = 56 + size * 54 + 7
        c.line(edge, top + 62, edge, top + 280, FIELD, 1.5, 'stroke-dasharray="4 6"')
        met = full[n] >= MARK_RUNS
        c.pill(edge - 18, top + 34, f"all six in {full[n]} of {size}, mark {MARK_RUNS}",
               GREEN_SOFT if met else AMBER_SOFT, GREEN if met else AMBER, 19, anchor="end",
               dot=GREEN if met else AMBER)
        rest = ordered[size:]
        everything = sum(int(r["known"]) == JOINTS for r in rest)
        c.text(edge + 20, top + 41, f"any place: all six in {everything} of {len(rest)}", 19, 500, DIM)
    c.text(48, 816, "Left of the dashed line: good camera places, which the mark counts. Numbers are the run seeds. "
           "stop: took a swaying curtain for a moving camera.", 17, 400, DIM)
    c.save("chart-exam.svg")


def accuracy_chart(runs):
    full = [r for r in runs if int(r["known"]) == JOINTS]
    errors = [[(float(r["axis_errors_deg"].split()[j]), r["webcams"]) for r in full] for j in range(JOINTS)]
    middles = [statistics.median(e for e, _ in joint) for joint in errors]
    hardest = middles.index(max(middles)) + 1
    where = "the last joint" if hardest == JOINTS else f"joint {hardest}"
    title = f"Joints near the base are found best; {where} is the hardest"
    c = Canvas(1200, 800, title, "True error of each joint axis on simulated arms. Median by joint, in degrees: "
               + ", ".join(f"{m:.2f}" for m in middles))
    heading(c, title, "True axis error of each joint, in the second exam on simulated arms and webcams.",
            f"Only the {len(full)} of {len(runs)} runs that know all six joints. Each step up is ten times more.")

    low, high = 0.01, 5.0
    top, bottom, left, step = 216, 690, 140, 170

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
        c.text(middle, bottom + 34, f"Joint {j + 1}", 21, 700, INK, "middle")
        c.text(middle, bottom + 62, f"middle {middles[j]:.2f}°", 19, 400, DIM, "middle")
    limit = place(MARK_ERROR)
    c.line(left, limit, left + step * JOINTS, limit, AMBER, 2.5, 'stroke-dasharray="10 7"')
    c.text(left - 16, limit + 6, f"{MARK_ERROR:g}°", 19, 700, AMBER, "end")
    x = 48
    for _, label, color in SETUPS:
        c.circle(x + 7, 180, 7, fill=color)
        x += 22 + c.text(x + 22, 187, label, 19, 500, color) + 34
    c.line(x, 180, x + 30, 180, INK, 4.5)
    x += 40 + c.text(x + 40, 187, "middle value", 19, 500, INK) + 34
    c.line(x, 180, x + 34, 180, AMBER, 2.5, 'stroke-dasharray="10 7"')
    c.text(x + 44, 187, "exam limit for the middle error of a run", 19, 500, AMBER)
    c.text(48, 780, f"Values under {low:g}° sit on the bottom line. Base joint is 1, the joint at the tip is {JOINTS}.",
           17, 400, DIM)
    c.save("chart-accuracy.svg")


def first_exam():
    """The runs of the first exam, with a run that did not end as one that knows nothing."""
    runs = results("scene-trial-exam-results.csv")
    seen = {r["seed"] for r in runs}
    for line in (TRIALS / "scene-trial-exam-runs.txt").read_text().splitlines():
        words = line.split()
        if words and words[-1] not in seen:
            runs.append({"scene": words[1], "seed": words[-1], "known": "0", "lost": True})
    return sorted(runs, key=lambda r: int(r["seed"]))


def tile(c, x, y, run):
    known = int(run["known"])
    full = known == JOINTS
    fill = TEAL if full else ("#cfe4ea" if known else WHITE)
    stroke = "none" if known else AMBER
    c.rect(x, y, 58, 46, r=8, fill=fill, stroke=stroke, sw=2)
    label = "?" if run.get("lost") else str(known)
    c.text(x + 29, y + 31, label, 22, 700, WHITE if full else (INK if known else AMBER), "middle")


def scene_row(c, y, label, note, runs):
    c.text(48, y + 30, label, 21, 700, INK)
    if note:
        c.text(196, y + 30, note, 19, 400, DIM)
    for i, run in enumerate(runs):
        tile(c, 350 + i * 68, y, run)
    full = sum(int(r["known"]) == JOINTS for r in runs)
    c.text(1152, y + 30, f"{full} of {len(runs)} know all six", 20, 500, INK if full else AMBER, "end")


def scene_chart(second):
    first = first_exam()
    screens = [r for r in first if r["scene"] == "screens"]
    blind = sum(int(r["known"]) == 0 for r in screens)
    stopped = sum("camera moves" in r["problem"] for r in second)
    stopped_scenes = {r["scene"] for r in second if "camera moves" in r["problem"]}
    if blind != len(screens) or stopped_scenes != {"curtain"}:
        raise ValueError("the results no longer say what the title says")
    title = f"Moving backgrounds stopped it: screens in {blind} runs, a curtain in {stopped}"
    c = Canvas(1200, 896, title, "Joints known in every run of both exams on simulated arms, by scene.")
    heading(c, title, "Both exams, simulated arms and webcams. Each tile is one run; the number is the joints "
            "known, of six.", "Both faults were changed after their exam. Those later runs are not shown.")
    y = 176
    c.rect(24, y, 1152, 264, fill=PANEL)
    c.text(48, y + 40, f"First exam, one webcam, {len(first)} runs", 24, 700, INK)
    for i, scene in enumerate(("brick", "tiles", "screens")):
        note = "changing" if scene == "screens" else ""
        scene_row(c, y + 62 + i * 64, scene.capitalize(), note, [r for r in first if r["scene"] == scene])
    y = 460
    c.rect(24, y, 1152, 388, fill=PANEL)
    c.text(48, y + 40, f"Second exam, newer program, {len(second)} runs", 24, 700, INK)
    for i, (scene, note) in enumerate((("carpet", ""), ("posters", ""), ("curtain", "swaying"))):
        for k, (n, label, _) in enumerate(SETUPS):
            row = y + 62 + i * 106 + k * 52
            runs = sorted((r for r in second if r["scene"] == scene and r["webcams"] == n),
                          key=lambda r: int(r["seed"]))
            c.text(196, row + 30, label.lower(), 19, 400, DIM)
            scene_row(c, row, scene.capitalize() if k == 0 else "", "", runs)
            if note and k == 1:
                c.text(48, row + 24, note, 19, 400, DIM)
    lost = [r["seed"] for r in first if r.get("lost")]
    c.text(48, 878, f"?: run {', '.join(lost)} did not end, and counts as nothing known. "
           "The two exams used other camera places.", 17, 400, DIM)
    c.save("chart-scenes.svg")


def main():
    second = results("scene-trial-exam-2-results.csv")
    exam_chart(second)
    accuracy_chart(second)
    scene_chart(second)


if __name__ == "__main__":
    main()
