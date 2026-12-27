"""Replay OpenArm examples against the original triangle meshes with Pinocchio and Coal.

See docs/openarm.md for arguments, scope and dependencies. Runs offline.
"""

from __future__ import annotations

import argparse
import xml.etree.ElementTree as ET
from collections import Counter
from itertools import combinations
from pathlib import Path

import coal
import numpy as np
import pinocchio as pin
from stoplane import openarm
from stoplane.demo import rollout, scenarios

BODY = {
    "column": "column",
    "diagonal_brace": "brace",
    "chest_cover": "chest",
    "base_plate": "base",
    "base_bracket_left": "base",
    "base_bracket_right": "base",
}
LINKS = ["shoulder", "hub", "upper", "elbow", "forearm", "wrist"]


def proxy(file, link):
    if file in BODY:
        return BODY[file]
    if file == "base_link":
        return "chest"
    side = "left" if link.startswith("openarm_left_") else "right"
    names = {"ee_base_link": "palm", "finger_inner": "fingers", "finger_outer": "fingers"}
    part = names[file] if file in names else LINKS[int(file[-1]) - 1]
    return side + "." + part


def load(urdf, root, pm):
    shapes = []
    loader = coal.MeshLoader()
    for link in ET.parse(urdf).findall("link"):
        for node in link.findall("collision"):
            mesh = node.find("geometry/mesh")
            name = Path(mesh.get("filename"))
            if name.stem.startswith("zed"):
                continue
            (path,) = root.rglob(name.name)
            xyz = np.fromstring(node.find("origin").get("xyz"), sep=" ")
            if any(np.fromstring(node.find("origin").get("rpy"), sep=" ")):
                raise ValueError("Expected the pinned model with axis-aligned mesh frames")
            geom = loader.load(str(path), np.fromstring(mesh.get("scale"), sep=" "))
            shapes.append(
                (proxy(name.stem, link.get("name")), pm.getFrameId(link.get("name")), xyz, geom)
            )
    if len(shapes) != 26:
        raise ValueError("Expected 26 mapped meshes")
    return shapes


def check(urdf: Path, root: Path):
    m = openarm()
    spec = m.spec
    pm = pin.buildModelFromUrdf(str(urdf))
    data = pm.createData()
    shapes = load(urdf, root, pm)
    ignored = {frozenset(p) for p in spec["ignore"]}
    joint = {c["name"]: c.get("joint") for c in spec["capsules"]}
    pairs = []
    for i, j in combinations(range(len(shapes)), 2):
        a, b = shapes[i][0], shapes[j][0]
        if joint[a] != joint[b] and frozenset([a, b]) not in ignored:
            pairs.append((i, j))
    query = coal.CollisionRequest()
    print(f"{len(shapes)} triangle meshes, {len(pairs)} monitored mesh pairs")
    for key, scenario in scenarios().items():
        for variant in ("baseline", "guard"):
            collisions = Counter()
            trace = rollout(scenario, variant)
            for f in trace:
                q = dict(zip(m.names, f.q, strict=True))
                for side, direction in (("left", 1), ("right", -1)):
                    for i in (1, 2):
                        q[f"openarm_{side}_finger_joint{i}"] = direction * scenario.aperture
                pin.framesForwardKinematics(pm, data, np.array([q[n] for n in list(pm.names)[1:]]))
                poses = [
                    coal.Transform3s(data.oMf[k].rotation, data.oMf[k] * p) for _, k, p, _ in shapes
                ]
                for i, j in pairs:
                    if coal.collide(
                        shapes[i][3],
                        poses[i],
                        shapes[j][3],
                        poses[j],
                        query,
                        coal.CollisionResult(),
                    ):
                        collisions[shapes[i][0], shapes[j][0]] += 1
                        break
            print(
                key,
                variant,
                sum(collisions.values()),
                "contact frames of",
                len(trace),
                dict(collisions),
            )
            expected = variant == "baseline" and key in ("cross", "body")
            if bool(collisions) != expected:
                raise RuntimeError("Unexpected sampled mesh result")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("urdf", type=Path)
    parser.add_argument("mesh_directory", type=Path)
    args = parser.parse_args()
    check(args.urdf, args.mesh_directory)
