"""Reproducible ideal-tracking rollouts. No robot drivers or network calls."""

from __future__ import annotations

import csv
import json
import math
from collections import Counter
from dataclasses import dataclass
from importlib.resources import files
from pathlib import Path

from .control import Guard, Values
from .model import Model, openarm

DT = 0.01
MARGIN = 0.01
STEPS = 240


@dataclass(frozen=True, slots=True)
class Scenario:
    title: str
    description: str
    target: Values
    aperture: float = 0.0
    dropout: float | None = None


def scenarios():
    home = openarm().home
    return {
        "cross": Scenario(
            "Passing arms",
            "Two clear goals. The fingers cross during the approach.",
            (-0.71, -0.12, 1.37, 1.11, 0.0, 0.0, 0.0, 0.98, -0.09, -0.58, 0.93, 0.0, 0.0, 0.0),
        ),
        "body": Scenario(
            "Torso",
            "Only the left arm moves. Its shortest approach cuts through the column.",
            (0.85, -0.21, 1.19, 0.89, 0.03, -0.12, 0.28, *home[7:]),
            0.4,
        ),
        "clear": Scenario(
            "Independent work",
            "Both arms stay in their own workspaces. Compare the two joint traces.",
            (-0.58, -0.51, -0.18, 1.42, 0.0, 0.0, 0.0, 0.23, 0.52, -0.13, 0.88, 0.0, 0.0, 0.0),
        ),
        "loss": Scenario(
            "Lost policy",
            "New observations stop at 160 ms. The guarded run decelerates and stays latched.",
            (-1.1, -0.57, -0.22, 1.73, 0.0, 0.0, 0.0, 0.19, 0.82, -0.2, 0.59, 0.0, 0.0, 0.0),
            dropout=0.16,
        ),
    }


@dataclass(frozen=True, slots=True)
class Frame:
    t: float
    q: Values
    v: Values
    gap: float
    pair: tuple[str, ...]
    mode: str
    reason: str
    bound: float
    stop_time: float


def rollout(scene: Scenario, variant: str = "guard") -> list[Frame]:
    """Same nominal joint law for all variants. The baseline holds its last target."""
    robot = openarm()
    if variant not in ("baseline", "stop", "guard"):
        raise ValueError("Unknown variant")
    model = robot
    if variant == "baseline":
        # Keep the exact servo implementation, bounds and rate. Only monitor an
        # unreachable plane instead of the robot, then score on the full model.
        spec = robot.spec
        model = Model(
            dict(
                joints=spec["joints"],
                capsules=[spec["capsules"][4]],
                planes=[dict(name="far", normal=[0, 0, 1], offset=-99)],
            )
        )
    guard = Guard(
        model, dt=DT, margin=MARGIN, omega=12.0 if variant == "guard" else 0.0, action_timeout=0.10
    )
    q, v = robot.home, (0.0,) * len(robot.names)
    check = robot.pose(q)
    trace = [Frame(0.0, q, v, check.gap, check.names, "track", "ok", check.gap, 0.0)]
    for i in range(STEPS):
        t = i * DT
        observed = t if variant == "baseline" or scene.dropout is None else min(t, scene.dropout)
        cmd = guard.step(q, v, scene.target, now=t, state_time=t, action_time=observed)
        if not cmd.valid:
            raise RuntimeError(f"{scene.title} fault at {t} s, {cmd.cause}")
        q, v = cmd.q, cmd.v
        check = robot.pose(q)
        trace.append(
            Frame(
                (i + 1) * DT,
                q,
                v,
                check.gap,
                check.names,
                cmd.mode,
                cmd.cause.issue,
                cmd.path.gap if variant != "baseline" else check.gap,
                cmd.stop_time,
            )
        )
    return trace


def summarize(scene, trace):
    actual = trace[1:]
    return dict(
        minimum_gap_mm=round(1000 * min(f.gap for f in trace), 3),
        peak_speed_rad_s=round(max(abs(v) for frame in actual for v in frame.v), 4),
        final_error_rad=round(math.dist(scene.target, trace[-1].q), 6),
        interventions=sum(f.mode != "track" for f in actual),
        modes=dict(Counter(f.mode for f in actual)),
        reasons=dict(Counter(f.reason for f in actual if f.reason != "ok")),
    )


def write_csv(path: Path, model: Model, trace: list[Frame]):
    with path.open("w", encoding="utf-8", newline="") as fp:
        writer = csv.writer(fp)
        writer.writerow(["time", *model.names])
        writer.writerows((frame.t, *frame.q) for frame in trace)


def _encode(model, trace):
    def encode(f):
        return [
            round(f.t * 1000),
            round(f.gap * 1000, 3),
            f.mode,
            f.reason,
            list(f.pair),
            round(f.stop_time * 1000),
            [round(coord * 1000) for a, b in model.forward(f.q) for p in (a, b) for coord in p],
            [round(q, 7) for q in f.q],
        ]

    return [encode(f) for f in trace]


def render(path: Path, examples):
    model = openarm()
    meta = [[s["name"], round(1000 * s["radius"])] for s in model.spec["capsules"]]
    dataset = []
    for key, (raw, guard) in examples.items():
        scene = scenarios()[key]
        dataset.append(
            dict(
                title=scene.title,
                caption=scene.description,
                raw=_encode(model, raw),
                guard=_encode(model, guard),
                key=key,
                summary=summarize(scene, guard),
                aperture=scene.aperture,
            )
        )
    geometry = json.loads(
        files("stoplane").joinpath("data/meshes.json").read_text(encoding="utf-8")
    )
    joints = [[j["xyz"], j["axis"]] for j in model.spec["joints"]]
    body = json.dumps(
        dict(shapes=meta, examples=dataset, margin=1000 * MARGIN, geometry=geometry, joints=joints),
        separators=(",", ":"),
        allow_nan=False,
    ).replace("<", "\\u003c")
    template = files("stoplane").joinpath("data/replay.html").read_text(encoding="utf-8")
    path.write_text(template.replace("__TRACE_DATA__", body), encoding="utf-8")


def demo(path: Path | None = None, csv_dir: Path | None = None):
    if csv_dir:
        csv_dir.mkdir(exist_ok=True, parents=True)
    examples = {}
    scores = {}
    for key, scenario in scenarios().items():
        traces = {variant: rollout(scenario, variant) for variant in ("baseline", "stop", "guard")}
        scores[key] = {k: summarize(scenario, v) for k, v in traces.items()}
        examples[key] = (traces["baseline"], traces["guard"])
        if csv_dir:
            for variant, trace in traces.items():
                write_csv(csv_dir / f"{key}-{variant}.csv", openarm(), trace)
    if path:
        render(path, examples)
    return scores
