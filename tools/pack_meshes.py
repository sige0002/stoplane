"""Index and quantize the pinned OpenArm collision geometry for the offline viewer."""

from __future__ import annotations

import json
import struct
from pathlib import Path

DATA = Path(__file__).resolve().parents[1] / "python/stoplane/data"


def mesh(path):
    points = {}
    faces = []
    with path.open("rb") as f:
        f.seek(80)
        (count,) = struct.unpack("<I", f.read(4))
        for _ in range(count):
            values = struct.unpack("<12x9f2x", f.read(50))
            for i in (0, 3, 6):
                point = tuple(round(x * 10000) for x in values[i : i + 3])
                faces.append(points.setdefault(point, len(points)))
    return [[x for point in points for x in point], faces]


def write(root):
    names = [
        "column",
        "chest_cover",
        "base_plate",
        "diagonal_brace",
        "base_bracket_left",
        "base_bracket_right",
        "base_link",
        *[f"link{i}" for i in range(1, 7)],
        "ee_base_link",
        "finger_inner",
        "finger_outer",
    ]
    geometry = {}
    for name in names:
        (path,) = root.rglob(name + ".stl")
        geometry[name] = mesh(path)
    out = DATA / "meshes.json"
    out.write_text(json.dumps(geometry, separators=(",", ":")) + "\n")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mesh_directory", type=Path)
    write(parser.parse_args().mesh_directory)
