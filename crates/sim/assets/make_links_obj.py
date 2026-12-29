# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy"]
# ///
"""The method of make_links.py for OBJ shapes with colors in MTL files.

make_links_obj.py <folder of the shape files> <grid in mm> <links.bin> <shape>...

Name one shape for each link, base first, without the ending ".obj". Each shape must
already be in the frame of its link. The color of a triangle is the number of its
diffuse color in the list that the script prints, which the simulator needs.

The model names its shapes in a xacro file, which needs ROS to expand. So the names
are given here in place of a robot file.
"""

import sys
from pathlib import Path

import numpy as np

from make_links import STEP, smaller


def colors_of(path):
    colors, name = {}, None
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        words = line.split()
        if words[:1] == ["newmtl"]:
            name = words[1]
        elif words[:1] == ["Kd"]:
            colors[name] = tuple(map(float, words[1:4]))
    return colors


def triangles_by_color(path):
    """The corners of the triangles of one shape, listed by their color."""
    points, faces, colors, color = [], {}, {}, None
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        words = line.split()
        if words[:1] == ["v"]:
            points.append([float(v) for v in words[1:4]])
        elif words[:1] == ["mtllib"]:
            colors = colors_of(path.with_name(words[1]))
        elif words[:1] == ["usemtl"]:
            color = colors[words[1]]
        elif words[:1] == ["f"]:
            # A negative number counts back from the last point.
            numbers = [int(word.split("/")[0]) for word in words[1:]]
            first, *others = [n - 1 if n > 0 else len(points) + n for n in numbers]
            faces.setdefault(color, []).extend([first, b, c] for b, c in zip(others, others[1:]))
    points = np.array(points)
    return {color: points[np.array(corners)] for color, corners in faces.items()}


def main():
    folder, grid, out = Path(sys.argv[1]), float(sys.argv[2]) / 1000, Path(sys.argv[3])
    layout = np.dtype([("corners", "<i2", 9), ("color", "u1")])
    palette, total = [], 0
    with out.open("wb") as file:
        for name in sys.argv[4:]:
            rows = []
            for color, corners in triangles_by_color(folder / f"{name}.obj").items():
                if color not in palette:
                    palette.append(color)
                corners = smaller(corners, grid)
                part = np.empty(len(corners), layout)
                part["corners"] = np.round(corners.reshape(-1, 9) / STEP)
                part["color"] = palette.index(color)
                rows.append(part)
            rows = np.concatenate(rows)
            total += len(rows)
            places = rows["corners"].reshape(-1, 3) * STEP
            print(name, len(rows), places.min(0).round(3).tolist(), places.max(0).round(3).tolist())
            file.write(np.uint32(len(rows)).tobytes())
            file.write(rows.tobytes())
    print("triangles", total)
    print("colors", palette)


if __name__ == "__main__":
    main()
