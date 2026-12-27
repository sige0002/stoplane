"""Rebuild the OpenArm preset with an already expanded v2.urdf. See docs/openarm.md."""

# Portions derived from OpenArm robot description, Copyright 2026 Enactic, Inc.
# SPDX-License-Identifier: Apache-2.0
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


def generate(path):
    root = ET.parse(path)
    parts = []
    exclusions = []
    joints = []

    def cap(name, a, b, r, joint=None):
        parts.append(
            dict(
                name=name,
                joint=joint,
                a=[v / 1000 for v in a],
                b=[v / 1000 for v in b],
                radius=r / 1000,
            )
        )

    cap("column", [0, 0, 25], [0, 0, 750], 48)
    cap("chest", [0, -91, 697], [0, 91, 697], 100)
    cap("base", [-155, 0, 4], [95, 0, 4], 98)
    cap("brace", [-122, 0, 20], [-40, 0, 200], 62)
    for side, sign in [("left", 1), ("right", -1)]:
        prefix = f"openarm_{side}_"

        def read(name, field, attr="xyz", prefix=prefix):
            node = root.find(f"joint[@name='{prefix}{name}']/{field}")
            return [float(x) for x in node.attrib[attr].split()]

        for j in range(1, 8):
            name = f"joint{j}"
            xyz = read(name, "origin")
            if j == 1:
                offset = read("base_link_mount_joint", "origin")
                xyz = [x + y for x, y in zip(xyz, offset, strict=True)]
            limit = root.find(f"joint[@name='{prefix}{name}']/limit").attrib
            joints.append(
                dict(
                    name=prefix + name,
                    parent=None if j == 1 else prefix + f"joint{j - 1}",
                    xyz=[round(x, 8) for x in xyz],
                    rpy=read(name, "origin", "rpy"),
                    axis=read(name, "axis"),
                    lower=float(limit["lower"]),
                    upper=float(limit["upper"]),
                    speed=min(float(limit["velocity"]), 1.8),
                    acceleration=6.0,
                )
            )
        shapes = [
            (1, "shoulder", [0, 0, 0], [0, sign * 85, 0], 61),
            (2, "hub", [0, 0, 0], [0, 0, -43], 61),
            (3, "upper", [0, 0, -7], [0, 0, -150], 49),
            (4, "elbow", [0, 0, 0], [0, 0, -75], 54),
            (5, "forearm", [0, 0, -10], [0, 0, -115], 47),
            (6, "wrist", [0, 0, 0], [0, 0, 0], 51),
            (7, "palm", [10.5, 0, -8], [10.5, 0, -83], 63),
            (7, "fingers", [0, -60, -113], [0, 60, -113], 69),
        ]
        for i, (j, name, a, b, r) in enumerate(shapes):
            cap(f"{side}.{name}", a, b, r, prefix + f"joint{j}")
            if j <= 3:
                for part in ("column", "chest") if j <= 2 else ("chest",):
                    exclusions.append([f"{side}.{name}", part])
            for k, other, *_ in shapes[:i]:
                if 0 < j - k <= 2:
                    exclusions.append([f"{side}.{name}", f"{side}.{other}"])
    return dict(
        name="OpenArm V2",
        joints=joints,
        capsules=parts,
        planes=[dict(name="floor", normal=[0, 0, 1], offset=0)],
        ignore=exclusions,
        home=[-0.4, -0.33, 0, 1.15, 0, 0, 0, 0.4, 0.33, 0, 1.15, 0, 0, 0],
    )


if __name__ == "__main__":
    path = Path(__file__).resolve().parents[1] / "python/stoplane/data/openarm.json"
    path.write_text(json.dumps(generate(sys.argv[1]), indent=2) + "\n")
