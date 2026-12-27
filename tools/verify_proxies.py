"""Audit the OpenArm preset against the pinned collision STLs, using NumPy only.

Pass a directory containing the STLs (recursively searched). The pinned geometry
has identity collision origins except for the palm. Both sides are mirrored in Y.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

DATA = Path(__file__).resolve().parents[1] / "python/stoplane/data/openarm.json"


def vertices(root: Path, name: str):
    paths = list(root.rglob(name + ".stl"))
    if len(paths) != 1:
        raise ValueError(f"Expected exactly one collision STL for {name}, found {paths}")
    dtype = [("normal", "<f4", (3,)), ("xyz", "<f4", (3, 3)), ("flags", "<u2")]
    return np.fromfile(paths[0], dtype=dtype, offset=84)["xyz"].reshape(-1, 3).astype(float)


def verify(root: Path):
    caps = {c["name"]: c for c in json.loads(DATA.read_text())["capsules"]}
    slack = {}

    def check(key, cap, points, reserve=0.0):
        c = caps[cap]
        a = np.array(c["a"])
        delta = np.array(c["b"]) - a
        u = np.clip((points - a) @ delta / max(1.0e-20, delta @ delta), 0.0, 1.0)
        distances = np.linalg.norm(points - a - u[:, None] * delta, axis=1)
        slack[key] = min(slack.get(key, np.inf), c["radius"] - max(distances) - reserve)

    body = {
        "column": "column",
        "chest_cover": "chest",
        "base_plate": "base",
        "diagonal_brace": "brace",
        "base_bracket_left": "base",
        "base_bracket_right": "base",
    }
    for part, cap in body.items():
        check(part, cap, vertices(root, part))
    for side, sign in (("left", 1), ("right", -1)):
        mirror = np.array([1.0, -sign, 1.0])
        check(
            side + ".mount", "chest", vertices(root, "base_link") * mirror + [0, sign * 0.03, 0.697]
        )
        for i, part in enumerate(["shoulder", "hub", "upper", "elbow", "forearm", "wrist"], 1):
            key = side + "." + part
            check(key, key, vertices(root, "link" + str(i)) * mirror)
        palm = vertices(root, "ee_base_link") * mirror + [0.0205, 0.0, 0.0]
        check(side + ".palm", side + ".palm", palm)
        for f, finger in ((1, "finger_inner"), (-1, "finger_outer")):
            p = vertices(root, finger) * mirror
            # Each intermediate angle is at most half a grid step from a sample.
            # Bound its displacement by the maximum arc length over that half step.
            angles = np.linspace(0, 0.7854, 65)
            reserve = max(np.linalg.norm(p[:, 1:], axis=1)) * (angles[1] - angles[0]) / 2
            for angle in angles:
                c, s = np.cos(angle), np.sin(-f * sign * angle)
                rotation = np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])
                points = p @ rotation.T + [-0.00143, -f * sign * 0.018, -0.068]
                check(side + "." + finger, side + ".fingers", points, reserve)
    return slack


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    slacks = verify(parser.parse_args().root)
    for name, value in slacks.items():
        print(f"{name:24} {value * 1e3:7.3f} mm inside")
    raise SystemExit(int(min(slacks.values()) < 0))
