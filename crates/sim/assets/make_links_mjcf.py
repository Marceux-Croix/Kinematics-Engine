# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy"]
# ///
"""The method of make_links.py for a model in the MuJoCo format with OBJ shapes.

make_links_mjcf.py <model.xml> <grid in mm> <links.bin>

The links are the bodies, each parent before its children, as the file lists them.
The color of a part is the number of its material in the file. The script also
prints the joint of each body and the masses, which the simulator needs as numbers.
"""

import sys
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import numpy as np

from make_links import STEP, smaller

COVER = 0.0012


def vector(element, name, default):
    return np.array(list(map(float, element.get(name, default).split())))


def turn_of(element):
    w, x, y, z = vector(element, "quat", "1 0 0 0") / np.linalg.norm(vector(element, "quat", "1 0 0 0"))
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def triangles(path):
    points, faces = [], []
    for line in path.read_text().splitlines():
        words = line.split()
        if words[:1] == ["v"]:
            points.append([float(v) for v in words[1:4]])
        elif words[:1] == ["f"]:
            corners = [int(word.split("/")[0]) - 1 for word in words[1:]]
            faces += [[corners[0], b, c] for b, c in zip(corners[1:], corners[2:])]
    return np.array(points)[np.array(faces)]


def grown(corners, by):
    """Moves each corner away from the middle of the shape, so that a cover that lies on
    another part does not flicker through it."""
    middle = (corners.reshape(-1, 3).max(0) + corners.reshape(-1, 3).min(0)) / 2
    away = corners - middle
    return corners + by * away / np.linalg.norm(away, axis=2, keepdims=True).clip(1e-9)


def main():
    model, grid, out = Path(sys.argv[1]), float(sys.argv[2]) / 1000, Path(sys.argv[3])
    root = ElementTree.parse(model).getroot()
    folder = model.parent / root.find("compiler").get("meshdir", ".")
    files = {m.get("name"): m.get("file") for m in root.find("asset").findall("mesh")}
    materials = [m.get("name") for m in root.find("asset").findall("material")]
    classes = {d.get("class"): d for d in root.iter("default") if d.get("class")}
    layout = np.dtype([("corners", "<i2", 9), ("color", "u1")])

    def setting(element, tag, name):
        if element.get(name) is not None:
            return element.get(name)
        default = classes.get(element.get("class"))
        own = None if default is None else default.find(tag)
        return None if own is None else own.get(name)

    total = 0
    with out.open("wb") as file:
        for body in root.find("worldbody").iter("body"):
            rows = []
            for geom in body.findall("geom"):
                mesh = setting(geom, "geom", "mesh")
                if mesh is None or geom.get("class") == "collision":
                    continue
                corners = triangles(folder / files[mesh]) @ turn_of(geom).T + vector(geom, "pos", "0 0 0")
                corners = smaller(corners, grid)
                material = materials.index(setting(geom, "geom", "material") or "black")
                if materials[material] == "white":
                    corners = grown(corners, COVER)
                part = np.empty(len(corners), layout)
                part["corners"] = np.round(corners.reshape(-1, 9) / STEP)
                part["color"] = material
                rows.append(part)
            rows = np.concatenate(rows)
            total += len(rows)
            file.write(np.uint32(len(rows)).tobytes())
            file.write(rows.tobytes())
            joint = body.find("joint")
            limits = None if joint is None else setting(joint, "joint", "range")
            places = rows["corners"].reshape(-1, 3) * STEP
            print(
                body.get("name"),
                body.get("pos"),
                body.get("quat"),
                limits,
                body.find("inertial").get("mass"),
                len(rows),
                places.min(0).round(3).tolist(),
                places.max(0).round(3).tolist(),
            )
    print("triangles", total)


main()
