"""Compare every link frame in a local URDF against Pinocchio. No mesh files needed."""

import argparse
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pinocchio as pin
from stoplane.urdf import from_urdf


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path)
    parser.add_argument("--lock", action="append", nargs=2, metavar=("JOINT", "Q"), default=[])
    parser.add_argument(
        "--continuous", action="append", nargs=3, metavar=("JOINT", "LOWER", "UPPER"), default=[]
    )
    parser.add_argument("--samples", type=int, default=150)
    parser.add_argument("--seed", type=int, default=142)
    parser.add_argument("--atol", type=float, default=1e-10, help="absolute tolerance in metres")
    args = parser.parse_args()
    if args.samples <= 0 or not 0 < args.atol < math.inf:
        parser.error("--samples and --atol must be positive and finite")
    locks = {j: float(q) for j, q in args.lock}
    continuous = {j: (float(a), float(b)) for j, a, b in args.continuous}
    if len(locks) != len(args.lock) or len(continuous) != len(args.continuous):
        parser.error("duplicate joint in --lock or --continuous")

    # Replace collision geometry to compare FK only. Use two off-axis points per
    # link so an axis reversal is visible even on links with no collision model.
    a, b = [0.12, 0.33, -0.07], [-0.31, 0.27, 0.11]
    links = [element.attrib["name"] for element in ET.parse(args.path).findall("link")]
    proxies = {link: [{"name": link, "a": a, "b": b, "radius": 0.015}] for link in links}
    robot = from_urdf(
        args.path,
        acceleration=1.0,
        speed=1.0,
        locked=locks,
        continuous=continuous,
        capsules=proxies,
    )
    spec = robot.spec
    reference = pin.buildModelFromUrdf(str(args.path), mimic=True)
    frames = [reference.getFrameId(c["name"], pin.BODY) for c in spec["capsules"]]
    if any(i == reference.nframes for i in frames):
        parser.error("Pinocchio is missing a URDF link frame")
    data = reference.createData()
    rng = np.random.default_rng(args.seed)
    maximum = 0.0
    for _ in range(args.samples):
        q = [rng.uniform(j["lower"], j["upper"]) for j in spec["joints"]]
        by_name = dict(zip(robot.names, q, strict=True)) | locks
        q_ref = pin.neutral(reference)
        for j, name in enumerate(reference.names):
            size = reference.nqs[j]
            if size == 0:  # universe or a mimic driven by another coordinate
                continue
            index = reference.idx_qs[j]
            value = by_name[name]
            if size == 1:
                q_ref[index] = value
            elif size == 2 and (name in continuous or name in locks):
                q_ref[index : index + 2] = [math.cos(value), math.sin(value)]
            else:
                parser.error(f"Unsupported reference joint {name!r}")
        pin.framesForwardKinematics(reference, data, q_ref)
        for frame, actual in zip(frames, robot.forward(q), strict=True):
            pose = data.oMf[frame]
            for point, xyz in zip((a, b), actual, strict=True):
                gap = float(np.linalg.norm(pose * np.asarray(point) - xyz))
                if not math.isfinite(gap):
                    parser.error("Non-finite comparison")
                maximum = max(maximum, gap)

    print(
        f"Compared {len(frames)} links, {args.samples} states, {2 * len(frames) * args.samples} points"
    )
    print(f"Maximum endpoint error {maximum:.3g} m (tolerance {args.atol:g} m)")
    return int(maximum > args.atol)


if __name__ == "__main__":
    raise SystemExit(main())
