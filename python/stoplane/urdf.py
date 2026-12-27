# SPDX-License-Identifier: Apache-2.0
"""Import an expanded local URDF into Stoplane's fixed-base capsule model."""

from __future__ import annotations

import math
import struct
import warnings
import xml.etree.ElementTree as ET
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path

from .model import Model

Vector = tuple[float, float, float]
Rotation = tuple[Vector, Vector, Vector]
Limit = float | Mapping[str, float]
_ZERO = (0.0, 0.0, 0.0)
_IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def _number(value, label: str, *, positive: bool = False) -> float:
    try:
        x = float(value)
    except (ValueError, TypeError, OverflowError):
        raise ValueError(f"Expected a finite number for {label}") from None
    if isinstance(value, bool) or not math.isfinite(x) or (positive and x <= 0):
        raise ValueError(f"Invalid {label} value {value!r}")
    return x


def _vector(data, size: int = 3) -> tuple[float, ...]:
    try:
        values = data.split() if isinstance(data, str) else tuple(data)
    except TypeError:
        raise ValueError(f"Expected {size} numbers, got {data!r}") from None
    if len(values) != size:
        raise ValueError(f"Expected {size} numbers, got {data!r}")
    return tuple(_number(v, "vector") for v in values)


def _unit(vector):
    length = math.hypot(*vector)
    if not math.isfinite(length) or length <= 1e-12:
        raise ValueError("Invalid axis or quaternion")
    return tuple(x / length for x in vector)


def _attr(element: ET.Element, key: str) -> str:
    value = element.get(key)
    if value is None or not value.strip():
        raise ValueError(f"Missing {key} on <{element.tag}>")
    return value


def _one(node: ET.Element, tag: str, *, optional: bool = False) -> ET.Element | None:
    children = node.findall(tag)
    if optional and not children:
        return None
    if len(children) != 1:
        raise ValueError(f"Expected a single <{tag}> in <{node.tag}>")
    return children[0]


def _multiply(matrix: Rotation, vector: Vector) -> Vector:
    x, y, z = vector
    return tuple(a * x + b * y + c * z for a, b, c in matrix)


def _quat(x: float, y: float, z: float, w: float) -> Rotation:
    x, y, z, w = _unit((x, y, z, w))
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
        (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
        (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
    )


@dataclass(frozen=True)
class _Pose:
    xyz: Vector = _ZERO
    rotation: Rotation = _IDENTITY

    def apply(self, point: Vector) -> Vector:
        rotated = _multiply(self.rotation, point)
        return tuple(t + d for t, d in zip(self.xyz, rotated, strict=True))

    def compose(self, other: _Pose) -> _Pose:
        columns = zip(*other.rotation, strict=True)
        transformed = [_multiply(self.rotation, col) for col in columns]
        return _Pose(self.apply(other.xyz), tuple(zip(*transformed, strict=True)))

    def rpy(self) -> Vector:
        # R = Rz(yaw) Ry(pitch) Rx(roll). At a pole fix roll to zero.
        a, b, c = self.rotation
        horizontal = math.hypot(a[0], b[0])
        pitch = math.atan2(-c[0], horizontal)
        if horizontal < 1e-12:
            return (0.0, pitch, math.atan2(-a[1], b[1]))
        return (math.atan2(c[1], c[2]), pitch, math.atan2(b[0], a[0]))


def _origin(element: ET.Element) -> _Pose:
    origin = _one(element, "origin", optional=True)
    if origin is None:
        return _Pose()
    if set(origin.attrib) - {"xyz", "rpy", "quat_xyzw"}:
        raise ValueError("Unsupported origin attributes")
    xyz = _vector(origin.get("xyz", _ZERO))
    if "quat_xyzw" in origin.attrib:
        if "rpy" in origin.attrib:
            raise ValueError("Specify only one of rpy and quat_xyzw")
        return _Pose(xyz, _quat(*_vector(origin.attrib["quat_xyzw"], 4)))
    roll, pitch, yaw = _vector(origin.get("rpy", _ZERO))
    cr, cp, cy = math.cos(roll), math.cos(pitch), math.cos(yaw)
    sr, sp, sy = math.sin(roll), math.sin(pitch), math.sin(yaw)
    return _Pose(
        xyz,
        (
            (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr),
        ),
    )


def _motion(axis: Vector, position: float, prismatic: bool) -> _Pose:
    if prismatic:
        return _Pose(tuple(position * i for i in axis))
    vector = (v * math.sin(position / 2) for v in axis)
    return _Pose(rotation=_quat(*vector, math.cos(position / 2)))


def _mesh_path(filename: str, root: Path, packages: Mapping[str, Path]) -> Path:
    # The package map is the complete search space. Do not consult ROS or the network.
    if "\\" in filename or "?" in filename or "#" in filename:
        raise ValueError(f"Invalid mesh path {filename!r}")
    if filename.startswith("package://"):
        name, separator, relative = filename.removeprefix("package://").partition("/")
        if name not in packages or not separator:
            raise ValueError(f"Unknown mesh package {name!r}, provide packages=...")
        root = packages[name]
    else:
        relative = filename
    if ":" in relative or Path(relative).is_absolute():
        raise ValueError(f"Expected a relative local mesh path, got {filename!r}")
    path = (root / relative).resolve()
    if not path.is_relative_to(root):
        raise ValueError(f"Mesh escapes its root: {filename!r}")
    if path.suffix.lower() not in {".stl", ".obj"}:
        raise ValueError(f"Unsupported mesh {filename!r}, supply an STL, OBJ or capsule override")
    if not path.is_file():
        raise ValueError(f"Missing local mesh {filename!r}")
    return path


def _vertices(path: Path) -> Iterable[Vector]:
    if path.suffix.lower() == ".obj":
        # All vertices matter, including those not referenced by a face.
        with path.open(encoding="utf-8-sig") as file:
            for line in file:
                fields = line.partition("#")[0].split()
                if not fields:
                    continue
                if fields[0] == "v":
                    yield _vector(fields[1:])
                elif fields[0] not in {
                    "vt",
                    "vn",
                    "f",
                    "l",
                    "p",
                    "o",
                    "g",
                    "usemtl",
                    "mtllib",
                    "s",
                }:
                    raise ValueError(f"Unsupported OBJ statement {fields[0]!r}")
        return
    data = path.read_bytes()
    # A binary header may also start with 'solid'. Check the triangle count first.
    if len(data) >= 84 and len(data) == 84 + 50 * struct.unpack_from("<I", data, 80)[0]:
        for triangle in struct.iter_unpack("<12x9f2x", memoryview(data)[84:]):
            for i in (0, 3, 6):
                yield triangle[i : i + 3]
        return
    try:
        lines = [line.split() for line in data.decode("ascii").splitlines() if line.strip()]
    except UnicodeDecodeError:
        raise ValueError(f"Invalid binary STL {path.name!r}") from None
    if not lines or lines[0][0].lower() != "solid" or lines[-1][0].lower() != "endsolid":
        raise ValueError(f"Invalid STL {path.name!r}")
    for fields in lines:
        tag = fields[0].lower()
        if tag == "vertex":
            yield _vector(fields[1:])
        elif tag not in {"solid", "endsolid", "facet", "outer", "endloop", "endfacet"}:
            raise ValueError(f"Unexpected STL entry {tag!r}")


def _mesh(path: Path, scale: Vector) -> tuple[Vector, Vector, float]:
    if 0 in scale:
        raise ValueError("Mesh scale cannot be zero")
    points = []
    for vertex in _vertices(path):
        point = tuple(s * x for s, x in zip(scale, vertex, strict=True))
        if any(not math.isfinite(x) or abs(x) > 1e4 for x in point):
            raise ValueError(f"Invalid mesh vertex in {path.name!r}, check units")
        points.append(point)
    if not points:
        raise ValueError(f"Empty mesh {path.name!r}")
    if path.suffix.lower() == ".stl" and len(points) % 3:
        raise ValueError(f"Incomplete triangles in {path.name!r}")
    # Enclose every scaled vertex. By convexity, every triangle lies in the capsule.
    low = tuple(min(p[i] for p in points) for i in range(3))
    high = tuple(max(p[i] for p in points) for i in range(3))
    center = [(a + b) / 2 for a, b in zip(low, high, strict=True)]
    axis = max(range(3), key=lambda i: high[i] - low[i])
    j, k = (axis + 1) % 3, (axis + 2) % 3
    radial = [(p[j] - center[j]) ** 2 + (p[k] - center[k]) ** 2 for p in points]
    if max(radial) == 0:
        raise ValueError(f"Degenerate mesh {path.name!r}")
    radius = math.sqrt(max(radial))
    # Retract the segment from the bounding-box ends until the end caps touch.
    start, end = high[axis], low[axis]
    for p, r2 in zip(points, radial, strict=True):
        allowance = math.sqrt(max(0.0, radius * radius - r2))
        start = min(start, p[axis] + allowance)
        end = max(end, p[axis] - allowance)
    if start > end:
        start = end = (start + end) / 2
    a, b = center.copy(), center.copy()
    a[axis], b[axis] = start, end
    # Add a tiny roundoff allowance after retraction so it cannot shrink the segment.
    return tuple(a), tuple(b), radius + 1e-10


def _geometry(collision: ET.Element, root: Path, packages: Mapping[str, Path]):
    geometry = _one(collision, "geometry")
    if len(geometry) != 1:
        raise ValueError("Expected exactly one collision primitive per <geometry>")
    shape = geometry[0]
    if len(shape):
        raise ValueError(f"Unexpected child of collision primitive {shape.tag!r}")
    if shape.tag == "sphere":
        return _ZERO, _ZERO, _number(shape.get("radius"), "sphere radius", positive=True)
    if shape.tag in {"cylinder", "capsule"}:
        radius = _number(shape.get("radius"), "radius", positive=True)
        half = _number(shape.get("length"), "length") / 2
        if half < 0 or (half == 0 and shape.tag == "cylinder"):
            raise ValueError(f"Invalid {shape.tag} length")
        return (0, 0, -half), (0, 0, half), radius
    if shape.tag == "box":
        sizes = _vector(_attr(shape, "size"))
        if min(sizes) <= 0:
            raise ValueError("Invalid box dimensions")
        axis = max(range(3), key=sizes.__getitem__)
        a, b = list(_ZERO), list(_ZERO)
        a[axis], b[axis] = -sizes[axis] / 2, sizes[axis] / 2
        radius = math.hypot(sizes[(axis + 1) % 3], sizes[(axis + 2) % 3]) / 2
        return tuple(a), tuple(b), radius
    if shape.tag == "mesh":
        file = _mesh_path(_attr(shape, "filename"), root, packages)
        return _mesh(file, _vector(shape.get("scale", "1 1 1")))
    raise ValueError(f"Unsupported collision primitive {shape.tag!r}")


def _named(nodes: Iterable[ET.Element]) -> dict[str, ET.Element]:
    result = {}
    for node in nodes:
        key = _attr(node, "name")
        if key in result:
            raise ValueError(f"Duplicate {node.tag} {key!r}")
        result[key] = node
    return result


def _read_robot(path: Path):
    xml = path.read_text(encoding="utf-8-sig")
    if "<!DOCTYPE" in xml or "<!ENTITY" in xml:
        raise ValueError("URDF cannot contain a DTD or entity declaration")
    try:
        robot = ET.fromstring(xml)
    except ET.ParseError as error:
        raise ValueError(f"Invalid URDF XML: {error}") from error
    if robot.tag != "robot" or any("xacro" in node.tag.lower() for node in robot.iter()):
        raise ValueError("Expected an expanded URDF <robot>. Expand Xacro before importing")
    version = robot.get("version", "1.0")
    if version not in ("1.0", "1.1", "1.2"):
        raise ValueError(f"Unsupported URDF version {version!r}")
    if version == "1.0" and (
        robot.find(".//origin[@quat_xyzw]") is not None
        or robot.find(".//geometry/capsule") is not None
    ):
        raise ValueError("Use URDF version 1.1 or later for quaternions and capsules")
    links = _named(robot.findall("link"))
    joints = _named(robot.findall("joint"))
    children = {name: [] for name in links}
    roots = set(links)
    for name, joint in joints.items():
        kind = _attr(joint, "type")
        if kind not in {"fixed", "prismatic", "revolute", "continuous"}:
            raise ValueError(f"Unsupported joint type {kind!r} at {name!r}")
        parent = _attr(_one(joint, "parent"), "link")
        child = _attr(_one(joint, "child"), "link")
        if parent not in links or child not in links:
            raise ValueError(f"Unknown link on joint {name!r}")
        if child not in roots:
            raise ValueError(f"Multiple incoming joints for link {child!r}")
        roots.remove(child)
        children[parent].append((child, name))
    if len(roots) != 1:
        raise ValueError("URDF must form a tree with exactly one root")
    return _attr(robot, "name"), links, joints, children, roots.pop()


def _locks(joints, requested):
    remaining = {}
    locked = {name: _number(v, f"lock {name}") for name, v in requested.items()}
    for name, joint in joints.items():
        mimic = _one(joint, "mimic", optional=True)
        if joint.get("type") == "fixed" and (name in locked or mimic is not None):
            raise ValueError(f"Cannot lock or mimic fixed joint {name!r}")
        if mimic is not None:
            remaining[name] = mimic
    if set(locked) - joints.keys():
        raise ValueError("Unknown locked joint")
    # A moving mimic cannot be represented as an independent Stoplane joint.
    while remaining:
        resolved = []
        for name, mimic in remaining.items():
            source = _attr(mimic, "joint")
            if source in remaining:
                continue
            if source not in locked:
                raise ValueError(f"Mimic {name!r} needs its source {source!r} locked")
            value = locked[source] * _number(mimic.get("multiplier", "1"), "multiplier") + _number(
                mimic.get("offset", "0"), "offset"
            )
            if name in locked and not math.isclose(locked[name], value, abs_tol=1e-12):
                raise ValueError(f"Inconsistent lock for mimic joint {name!r}")
            locked[name] = _number(value, "mimic position")
            resolved.append(name)
        if not resolved:
            raise ValueError("Cyclic mimic references")
        for name in resolved:
            del remaining[name]
    return locked


def _bound(name, setting, limit, keys):
    values = []
    if isinstance(setting, Mapping):
        if name in setting:
            values.append(_number(setting[name], keys[0], positive=True))
    elif setting is not None:
        values.append(_number(setting, keys[0], positive=True))
    if limit is not None and keys[0] in limit.attrib:
        values.append(_number(limit.get(keys[0]), keys[0], positive=True))
    if not values:
        raise ValueError(f"Missing {keys[0]} for joint {name!r}")
    # An additional deceleration cap can tighten a known acceleration limit.
    for key in keys[1:]:
        if limit is not None and key in limit.attrib:
            values.append(_number(limit.get(key), key, positive=True))
    return min(values)


def _frames(joints, children, root, locked, continuous, speed, acceleration):
    active = []
    frames = {}
    pending = [(root, None, None, _Pose())]
    while pending:
        link, name, parent, pose = pending.pop()
        if name is not None:
            joint = joints[name]
            pose = pose.compose(_origin(joint))
            kind = joint.get("type")
            if kind != "fixed":
                axis_tag = _one(joint, "axis", optional=True)
                axis = _unit(_vector(_attr(axis_tag, "xyz") if axis_tag is not None else "1 0 0"))
                limit = _one(joint, "limit", optional=True)
                if kind == "continuous":
                    if name not in locked and name not in continuous:
                        raise ValueError(f"Provide finite continuous bounds for joint {name!r}")
                    lower, upper = _vector(continuous.get(name, (0, 0)), 2)
                    kind = "revolute"
                else:
                    if limit is None:
                        raise ValueError(f"Missing <limit> on joint {name!r}")
                    lower = _number(limit.get("lower"), "lower")
                    upper = _number(limit.get("upper"), "upper")
                if name in locked:
                    if joint.get("type") != "continuous" and not lower <= locked[name] <= upper:
                        raise ValueError(f"Lock outside limits for joint {name!r}")
                    pose = pose.compose(_motion(axis, locked[name], kind == "prismatic"))
                else:
                    active.append(
                        {
                            "name": name,
                            "type": kind,
                            "parent": parent,
                            "xyz": list(pose.xyz),
                            "rpy": list(pose.rpy()),
                            "axis": list(axis),
                            "lower": lower,
                            "upper": upper,
                            "speed": _bound(name, speed, limit, ("velocity",)),
                            "acceleration": _bound(
                                name, acceleration, limit, ("acceleration", "deceleration")
                            ),
                        }
                    )
                    # The new moving frame becomes the reference for its entire fixed subtree.
                    parent, pose = name, _Pose()
        frames[link] = (parent, pose)
        for child, child_joint in reversed(children[link]):
            pending.append((child, child_joint, parent, pose))
    if len(frames) != len(children):
        raise ValueError("Disconnected cycle in URDF")
    return active, frames


def _shapes(link, element, pose, root, packages, overrides):
    if overrides is not None:
        if not overrides:
            raise ValueError(f"Empty proxy for {link!r}. Use exclude_links to remove geometry")
        for i, c in enumerate(overrides):
            if not isinstance(c, Mapping) or not {"a", "b", "radius"} <= c.keys() <= {
                "a",
                "b",
                "radius",
                "name",
            }:
                raise ValueError(f"Invalid capsule override on link {link!r}")
            name = c.get("name", f"{link}:{i}")
            yield (
                name,
                pose.apply(_vector(c["a"])),
                pose.apply(_vector(c["b"])),
                _number(c["radius"], "radius", positive=True),
            )
        return
    for i, collision in enumerate(element.findall("collision")):
        start, end, radius = _geometry(collision, root, packages)
        transform = pose.compose(_origin(collision))
        yield f"{link}:{i}", transform.apply(start), transform.apply(end), radius


def from_urdf(
    path: str | Path,
    *,
    acceleration: Limit,
    speed: Limit | None = None,
    locked: Mapping[str, float] | None = None,
    continuous: Mapping[str, Sequence[float]] | None = None,
    home: Mapping[str, float] | None = None,
    packages: Mapping[str, str | Path] | None = None,
    capsules: Mapping[str, Sequence[Mapping]] | None = None,
    exclude_links: Iterable[str] = (),
    ignore: Iterable[tuple[str, str]] = (),
    planes: Iterable[Mapping] = (),
) -> Model:
    """Load a local, expanded URDF. All units are metres, radians and seconds.

    Pass a scalar or joint-name map for acceleration. Any supplied speed and
    acceleration bounds tighten the URDF limits. All coordinates are ordered
    by depth-first traversal of joints in XML sibling order. The model.names
    tuple gives the exact order.

    The packages mapping is the only resolver for package:// meshes. Relative
    meshes must stay inside the URDF directory. A capsules[link] list replaces
    that link's whole collision model with explicit link-frame capsules.
    ignore pairs are URDF link names. No pair between different moving frames
    is silently excluded. See docs/urdf.md for constraints and worked examples.
    """
    path = Path(path).resolve()
    name, links, joints, children, root = _read_robot(path)
    roots = {key: Path(value).resolve() for key, value in (packages or {}).items()}
    locked = _locks(joints, locked or {})
    continuous = continuous or {}
    capsules = capsules or {}
    if isinstance(exclude_links, str):
        raise ValueError("Pass a collection of link names to exclude_links")
    excluded = set(exclude_links)
    if (excluded | capsules.keys()) - links.keys() or excluded & capsules.keys():
        raise ValueError("Unknown or conflicting link exclusions and capsule overrides")
    moving = {j for j, x in joints.items() if x.get("type") != "fixed" and j not in locked}
    if set(continuous) - {j for j in moving if joints[j].get("type") == "continuous"}:
        raise ValueError("Unknown continuous joint")
    for key, setting in (("speed", speed), ("acceleration", acceleration)):
        if isinstance(setting, Mapping):
            if set(setting) - moving:
                raise ValueError(f"Unknown or inactive joint in {key}")
        elif key == "acceleration" or setting is not None:
            _number(setting, key, positive=True)
    active, frames = _frames(joints, children, root, locked, continuous, speed, acceleration)
    shapes = []
    unmodeled = []
    by_link = {}
    for link, (parent, pose) in frames.items():
        if link in excluded:
            continue
        if link in capsules and capsules[link] is None:
            raise ValueError(f"Invalid capsule override on link {link!r}")
        try:
            for label, a, b, radius in _shapes(
                link, links[link], pose, path.parent, roots, capsules.get(link)
            ):
                by_link.setdefault(link, []).append(label)
                shapes.append(
                    {"name": label, "joint": parent, "a": list(a), "b": list(b), "radius": radius}
                )
        except (TypeError, ValueError, OSError) as exc:
            raise ValueError(f"Cannot import collision geometry of {link!r}: {exc}") from exc
        if link not in by_link and (
            links[link].find("visual") is not None or links[link].find("inertial") is not None
        ):
            unmodeled.append(link)
    if unmodeled:
        warnings.warn(
            f"No collision geometry for {', '.join(unmodeled)}. "
            "Supply capsules or explicitly exclude these links after review.",
            UserWarning,
            stacklevel=2,
        )
    pairs = []
    for pair in ignore:
        if isinstance(pair, str) or len(pair) != 2:
            raise ValueError("Expected a pair of link names in ignore")
        x, y = pair
        if x == y or x not in by_link or y not in by_link:
            raise ValueError(f"Invalid ignored link pair {pair!r}. Both links need geometry")
        pairs.extend([a, b] for a in by_link[x] for b in by_link[y])
    spec = {
        "name": name,
        "joints": active,
        "capsules": shapes,
        "ignore": pairs,
        "planes": list(planes),
    }
    if home is not None:
        if set(home) != moving:
            raise ValueError("Home must specify all active joints exactly once")
        positions = [_number(home[j["name"]], "home position") for j in active]
        if any(not j["lower"] <= q <= j["upper"] for j, q in zip(active, positions, strict=True)):
            raise ValueError("Home outside joint limits")
        spec["home"] = positions
    return Model(spec)
