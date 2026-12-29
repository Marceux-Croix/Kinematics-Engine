# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy"]
# ///
"""Joins the parts of each link of a robot and makes them smaller.

make_links.py <robot.urdf> <folder of the shape files> <grid in mm> <links.bin>

The file holds, for each link: the number of triangles, then for each triangle nine
coordinates in steps of 0.05 mm (16 bits) and one color number.
"""

import sys
import xml.etree.ElementTree as ElementTree
from pathlib import Path

import numpy as np

STEP = 5e-5
PLASTIC, MOTOR, FINGER = 0, 1, 2


def pose(element):
    roll, pitch, yaw = map(float, element.get("rpy").split())
    (a, b), (c, d), (e, f) = ((np.cos(v), np.sin(v)) for v in (roll, pitch, yaw))
    about_x = np.array([[1, 0, 0], [0, a, -b], [0, b, a]])
    about_y = np.array([[c, 0, d], [0, 1, 0], [-d, 0, c]])
    about_z = np.array([[e, -f, 0], [f, e, 0], [0, 0, 1]])
    return about_z @ about_y @ about_x, np.array(list(map(float, element.get("xyz").split())))


def triangles(path):
    layout = np.dtype([("normal", "<f4", 3), ("corners", "<f4", (3, 3)), ("extra", "<u2")])
    return np.frombuffer(path.read_bytes()[84:], layout)["corners"].astype(float)


def smaller(corners, grid):
    corners = np.round(corners / grid) * grid
    a, b, c = corners[:, 0], corners[:, 1], corners[:, 2]
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1)
    corners = corners[area > 1e-9]
    _, first = np.unique(np.sort(corners.round(6).view("f8,f8,f8"), axis=1), axis=0, return_index=True)
    return corners[np.sort(first)]


def color_of(mesh):
    if "sts3215" in mesh:
        return MOTOR
    return FINGER if "wrist_roll_follower" in mesh else PLASTIC


def chain(robot):
    """The links in the order of the joints that turn, base first."""
    joints = [joint for joint in robot.findall("joint") if joint.get("type") == "revolute"]
    after = {j.find("parent").get("link"): j.find("child").get("link") for j in joints}
    link = next(parent for parent in after if parent not in after.values())
    while link:
        yield link
        link = after.get(link)


def main():
    urdf, folder, out = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[4])
    grid = float(sys.argv[3]) / 1000
    robot = ElementTree.parse(urdf).getroot()
    links = {link.get("name"): link for link in robot.findall("link")}
    layout = np.dtype([("corners", "<i2", 9), ("color", "u1")])
    with out.open("wb") as file:
        for name in chain(robot):
            rows = []
            for visual in links[name].findall("visual"):
                mesh = Path(visual.find("geometry/mesh").get("filename")).name
                turn, shift = pose(visual.find("origin"))
                corners = smaller(triangles(folder / mesh) @ turn.T + shift, grid)
                part = np.empty(len(corners), layout)
                part["corners"] = np.round(corners.reshape(-1, 9) / STEP)
                part["color"] = color_of(mesh)
                rows.append(part)
            rows = np.concatenate(rows)
            places = rows["corners"].reshape(-1, 3) * STEP
            print(name, len(rows), places.min(0).round(3), places.max(0).round(3))
            file.write(np.uint32(len(rows)).tobytes())
            file.write(rows.tobytes())


if __name__ == "__main__":
    main()
