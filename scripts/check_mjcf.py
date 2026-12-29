# /// script
# requires-python = ">=3.11"
# dependencies = ["mujoco"]
# ///
"""Evidence that MuJoCo loads our models and that its joints agree with our truth.

cargo run -p mechanism --example write_mjcf -- <folder>
uv run scripts/check_mjcf.py <folder>

For each pose the motor positions go to the actuators, MuJoCo runs without gravity
until the machine rests, and each joint is compared with the truth.
"""

import math
import sys
from pathlib import Path

import mujoco

SECONDS = 4.0
MOST_DEGREES = 0.1
MOST_METERS = 1e-4


def numbers(words):
    return [float(word) for word in words.split()]


def check(model_file):
    model = mujoco.MjModel.from_xml_path(str(model_file))
    model.opt.gravity[:] = 0
    data = mujoco.MjData(model)
    worst_turn, worst_slide = 0.0, 0.0
    for line in model_file.with_suffix(".truth").read_text().splitlines():
        motors, joints = map(numbers, line.split(";"))
        start = data.ctrl.copy()
        # The motors move there slowly, as real ones do, so that a loop cannot flip.
        steps = int(SECONDS / model.opt.timestep)
        for step in range(steps):
            share = min(1.0, 2 * step / steps)
            for number, goal in enumerate(motors):
                motor = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, str(number + 1))
                data.ctrl[motor] = start[motor] + share * (goal - start[motor])
            mujoco.mj_step(model, data)
        for index, truth in enumerate(joints):
            joint = model.joint(f"joint {index + 1}")
            off = abs(data.qpos[joint.qposadr[0]] - truth)
            if joint.type[0] == mujoco.mjtJoint.mjJNT_SLIDE:
                worst_slide = max(worst_slide, off)
            else:
                worst_turn = max(worst_turn, math.degrees(off))
    print(
        f"{model_file.stem}: {model.njnt} joints, {model.neq} equalities, "
        f"worst turn {worst_turn:.4f} degrees, worst slide {1000 * worst_slide:.4f} mm"
    )
    return worst_turn <= MOST_DEGREES and worst_slide <= MOST_METERS


def main():
    files = sorted(Path(sys.argv[1]).glob("*.xml"))
    good = [check(file) for file in files]
    sys.exit(0 if files and all(good) else 1)


main()
