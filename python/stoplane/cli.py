"""Console commands for offline evaluation."""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict
from pathlib import Path

from .audit import audit, read_csv
from .demo import demo
from .model import Model, openarm
from .urdf import from_urdf


def parser():
    p = argparse.ArgumentParser(prog="stoplane", description="Check the entire path to rest.")
    sub = p.add_subparsers(dest="command", required=True)
    d = sub.add_parser("demo", help="Run four OpenArm simulations")
    d.add_argument("--out", type=Path, help="Save a standalone interactive HTML replay")
    d.add_argument("--csv-dir", type=Path, help="Export one named joint CSV per run")
    d.add_argument("--json", action="store_true")
    u = sub.add_parser("import", help="Fit a local URDF to a JSON capsule model")
    u.add_argument("urdf", type=Path)
    u.add_argument("--out", type=Path, required=True)
    u.add_argument("--config", type=Path, help="JSON object of from_urdf keyword arguments")
    u.add_argument(
        "--acceleration",
        type=float,
        help="Positive joint acceleration limit (required if omitted from config)",
    )
    u.add_argument("--speed", type=float)
    for name, help_text in (
        ("inspect", "Print model order, exclusions and home check"),
        ("audit", "Check a named joint CSV"),
    ):
        cmd = sub.add_parser(name, help=help_text)
        cmd.add_argument(
            "--model", type=Path, help="JSON robot file. Defaults to the OpenArm V2 preset."
        )
        cmd.add_argument(
            "--margin", type=float, default=0.01, help="Clearance in metres, default 0.01"
        )
        if name == "audit":
            cmd.add_argument("csv", type=Path)
            cmd.add_argument(
                "--dt", type=float, help="Seconds between samples when there is no time column"
            )
            cmd.add_argument(
                "--budget", type=int, default=127, help="Interval evaluations per segment"
            )
    return p


def main(argv=None) -> int:
    args = parser().parse_args(argv)
    try:
        if args.command == "demo":
            scores = demo(args.out, args.csv_dir)
            if args.json:
                print(json.dumps(scores, indent=2, allow_nan=False))
            else:
                print("OpenArm V2   /   minimum sampled capsule gap (mm)   /   10 mm margin")
                print(f"{'scenario':<14}{'joint limits':>14}{'stop check':>14}{'CBF + stop':>14}")
                for name, variants in scores.items():
                    print(
                        f"{name:<14}"
                        + "".join(f"{v['minimum_gap_mm']:>14.2f}" for v in variants.values())
                    )
                if args.out:
                    print(f"Replay saved to {args.out}")
                if args.csv_dir:
                    print(f"Joint samples saved in {args.csv_dir}")
            return 0
        if args.command == "import":
            options = json.loads(args.config.read_text(encoding="utf-8")) if args.config else {}
            for key in ("speed", "acceleration"):
                if getattr(args, key) is not None:
                    options[key] = getattr(args, key)
            if "acceleration" not in options:
                raise ValueError("Set --acceleration or provide acceleration in --config")
            model = from_urdf(args.urdf, **options)
            # Never overwrite a previous model or the input URDF by accident.
            with args.out.open("x", encoding="utf-8") as stream:
                json.dump(model.spec, stream, indent=2, allow_nan=False)
                stream.write("\n")
            print(f"Saved {len(model.names)} axes and {model.pairs} monitored pairs to {args.out}")
            print("Review fitted geometry, exclusions and home pose with stoplane inspect.")
            return 0

        model = Model.load(args.model) if args.model else openarm()
        if args.command == "inspect":
            result = model.pose(model.home, args.margin)
            print(
                json.dumps(
                    dict(
                        robot=model.name,
                        joints=model.names,
                        home=model.home,
                        margin=args.margin,
                        home_check=asdict(result),
                        pairs=model.pairs,
                        ignore=model.spec.get("ignore", []),
                    ),
                    indent=2,
                    allow_nan=False,
                )
            )
            return 0 if result.ok else 1
        rows, times = read_csv(model, args.csv, args.dt)
        report = audit(model, rows, times=times, margin=args.margin, budget=args.budget)
        print(
            json.dumps(
                {"speed_checked": times is not None, **asdict(report)}, indent=2, allow_nan=False
            )
        )
        return 0 if report.ok else 1
    except (ValueError, TypeError, RuntimeError, OSError, KeyError, OverflowError) as e:
        print(f"stoplane: {e}", file=sys.stderr)
        return 2
