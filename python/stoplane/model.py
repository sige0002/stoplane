"""Robot description and stateless clearance queries. Distances in m, angles in rad."""

from __future__ import annotations

import json
import math
from collections.abc import Mapping, Sequence
from copy import deepcopy
from dataclasses import dataclass
from importlib.resources import files
from pathlib import Path

from . import _core

Vector = Sequence[float]


@dataclass(frozen=True, slots=True)
class Check:
    """Gap is a lower bound on accepted intervals and a sample on violations."""

    issue: str
    gap: float | None
    names: tuple[str, ...]
    u: float
    evaluations: int

    @property
    def ok(self) -> bool:
        return self.issue == "ok"


def _validate_keys(row, *, required, optional=()):
    if not isinstance(row, Mapping):
        raise ValueError("Expected an object")
    missing = set(required).difference(row)
    unknown = set(row).difference(required, optional)
    if missing or unknown:
        raise ValueError(f"Missing fields {sorted(missing)}. Unknown fields {sorted(unknown)}")


class Model:
    """A kinematic tree and its collision geometry, built from a plain dictionary."""

    def __init__(self, spec: Mapping):
        _validate_keys(
            spec, required=("joints", "capsules"), optional=("planes", "name", "ignore", "home")
        )
        self._spec = deepcopy(dict(spec))
        d = self.spec
        self.name = str(d.get("name", "robot"))
        indices = {None: -1}
        for i, j in enumerate(d["joints"]):
            _validate_keys(
                j,
                required=("name", "axis", "lower", "upper", "speed", "acceleration"),
                optional=("parent", "xyz", "rpy", "type", "error"),
            )
            if j.get("type", "revolute") not in ("revolute", "prismatic"):
                raise ValueError("Joint type must be revolute or prismatic")
            if j.get("parent") not in indices:
                raise ValueError("Place parents before children in joints")
            if j["name"] in indices or not isinstance(j["name"], str):
                raise ValueError("Joints must have unique string names")
            j["parent"] = indices[j.get("parent")]
            indices[j["name"]] = i
            j["prismatic"] = j.get("type") == "prismatic"
            j.setdefault("xyz", [0.0, 0.0, 0.0])
            j.setdefault("rpy", [0.0, 0.0, 0.0])
            j.setdefault("error", 0.0)
        self.names = tuple(j["name"] for j in d["joints"])
        for c in d["capsules"]:
            _validate_keys(c, required=("name", "a", "b", "radius"), optional=("joint",))
            if c.get("joint") not in indices:
                raise ValueError(f"Unknown capsule parent for {c['name']}")
            c["joint"] = indices[c.get("joint")]
        for plane in d.setdefault("planes", []):
            _validate_keys(plane, required=("name", "normal", "offset"))
        d.setdefault("ignore", [])
        try:
            self._native = _core.Model(d)
        except (TypeError, RuntimeError) as e:
            raise ValueError(f"Invalid robot model. {e}") from e
        default = [
            max(j["lower"] + j["error"], min(0.0, j["upper"] - j["error"])) for j in d["joints"]
        ]
        self.home = tuple(float(x) for x in d.get("home", default))
        if len(self.home) != len(self.names) or not all(math.isfinite(x) for x in self.home):
            raise ValueError("Home must contain one finite value per joint")

    @property
    def spec(self) -> dict:
        """A copy suitable for editing or saving as JSON."""
        return deepcopy(self._spec)

    @property
    def pairs(self) -> int:
        return self._native.pairs

    @classmethod
    def load(cls, path: str | Path) -> Model:
        return cls(json.loads(Path(path).read_text(encoding="utf-8")))

    def ordered(self, values: Mapping[str, float]) -> tuple[float, ...]:
        """Reorder a complete name -> value mapping. Reject missing or extra axes."""
        if set(values) != set(self.names):
            raise ValueError("Mismatched joint names")
        return tuple(float(values[name]) for name in self.names)

    def pose(self, q: Vector, margin: float = 0.0) -> Check:
        return Check(*self._native.pose(q, margin))

    def sweep(self, start: Vector, end: Vector, margin: float = 0.0, budget: int = 127) -> Check:
        """Check the entire straight segment in joint space."""
        return Check(*self._native.sweep(start, end, margin, budget))

    def quadratic(
        self, a: Vector, b: Vector, c: Vector, margin: float = 0.0, budget: int = 127
    ) -> Check:
        """Check a quadratic Bézier segment with control points a, b, c in joint space."""
        return Check(*self._native.quadratic(a, b, c, margin, budget))

    def forward(self, q: Vector) -> list:
        """World-space (a,b) endpoints in capsule order, without enforcing limits."""
        return self._native.forward(q)


def openarm() -> Model:
    """OpenArm v2 bimanual example. Read docs/openarm.md before using the geometry."""
    return Model(
        json.loads(files("stoplane").joinpath("data/openarm.json").read_text(encoding="utf-8"))
    )
