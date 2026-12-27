"""Piecewise-linear path audit for joint logs."""

from __future__ import annotations

import csv
import math
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path

from .model import Check, Model, Vector


@dataclass(frozen=True, slots=True)
class Audit:
    ok: bool
    samples: int
    segment: int
    time: float | None
    result: Check
    evaluations: int


def read_csv(model: Model, path: str | Path, dt: float | None = None):
    """Named joint columns, optionally accompanied by a 'time' column in seconds."""
    with Path(path).open(encoding="utf-8-sig", newline="") as f:
        reader = csv.reader(f)
        header = next(reader, [])
        if (
            len(header) != len(set(header))
            or "time" in model.names
            or set(header) - {"time"} != set(model.names)
        ):
            raise ValueError("Expect all and only unique model joint columns and optional time")
        if "time" in header and dt is not None:
            raise ValueError("Use either dt or time column")
        if dt is not None and (not math.isfinite(dt) or dt <= 0):
            raise ValueError("Use a positive finite dt")
        indices = [header.index(n) for n in model.names]
        times = [] if "time" in header or dt is not None else None
        rows = []
        for i, row in enumerate(reader):
            if len(row) != len(header):
                raise ValueError(f"Column count on row {i + 2}")
            rows.append(tuple(float(row[j]) for j in indices))
            if "time" in header:
                times.append(float(row[header.index("time")]))
            elif dt is not None:
                times.append(dt * i)
    return rows, times


def audit(
    model: Model,
    positions: Iterable[Vector],
    *,
    times: Iterable[float] | None = None,
    margin: float = 0.01,
    budget: int = 127,
) -> Audit:
    """Check position, swept clearance and, with timestamps, segment speed.

    On failure, returns a witness in the first rejected segment. The witness
    does not locate first contact. Acceleration at segment knots is undefined.
    """
    rows = list(positions)
    if not rows:
        raise ValueError("Empty path")
    stamps = None if times is None else list(times)
    if stamps is not None and (
        len(rows) != len(stamps)
        or any(not math.isfinite(t) for t in stamps)
        or any(x >= y for x, y in zip(stamps, stamps[1:], strict=False))
    ):
        raise ValueError("One strictly increasing finite time per sample")

    def at(i, u):
        if stamps is None:
            return None
        return stamps[i] + u * (stamps[min(i + 1, len(stamps) - 1)] - stamps[i])

    best = model.pose(rows[0], margin)
    evaluations = best.evaluations
    if not best.ok:
        return Audit(False, len(rows), 0, at(0, 0), best, evaluations)
    tightest = 0
    limits = [j["speed"] for j in model.spec["joints"]]
    for i, (a, b) in enumerate(zip(rows, rows[1:], strict=False)):
        c = model.sweep(a, b, margin, budget)
        evaluations += c.evaluations
        if not c.ok:
            return Audit(False, len(rows), i, at(i, c.u), c, evaluations)
        if stamps is not None:
            duration = stamps[i + 1] - stamps[i]
            for j, limit in enumerate(limits):
                if abs(b[j] - a[j]) > limit * duration + 1.0e-12:
                    issue = Check("speed", None, (model.names[j],), 0.0, 0)
                    return Audit(False, len(rows), i, stamps[i], issue, evaluations)
        if c.gap < best.gap:
            tightest, best = i, c
    return Audit(True, len(rows), tightest, at(tightest, best.u), best, evaluations)
