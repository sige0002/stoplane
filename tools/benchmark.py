"""A matched, seeded simulation suite. Invoke after installing Stoplane."""

from __future__ import annotations

import argparse
import json
import math
import platform
from random import Random
from time import perf_counter_ns

from stoplane import Guard, Model, openarm
from stoplane.demo import DT, MARGIN, STEPS


def goals(robot, count, seed):
    rng = Random(seed)
    result = []
    # Independent reaches towards the shared middle. No path feasibility filter.
    while len(result) < count:
        rand = rng.uniform
        q = []
        for sign in (1, -1):
            q.extend(
                [
                    sign * rand(-1.0, 0.9),
                    sign * rand(-0.45, 0.15),
                    sign * rand(-0.15, 1.45),
                    rand(0.45, 2.0),
                    rand(-0.25, 0.25),
                    rand(-0.3, 0.3),
                    rand(-0.25, 0.25),
                ]
            )
        if robot.pose(q, MARGIN).ok:
            result.append(tuple(q))
    return result


def score(robot, model, targets, omega):
    contacts = small_gap = arrived = completed = failed = interventions = 0
    times = []
    for target in targets:
        guard = Guard(model, dt=DT, margin=MARGIN, omega=omega)
        q, v = robot.home, (0.0,) * len(robot.names)
        gap = math.inf
        valid = True
        for i in range(STEPS):
            t = i * DT
            start = perf_counter_ns()
            cmd = guard.step(q, v, target, now=t, state_time=t, action_time=t)
            times.append(perf_counter_ns() - start)
            if not cmd.valid:
                valid = False
                break
            if cmd.mode != "track":
                interventions += 1
            q, v = cmd.q, cmd.v
            gap = min(gap, robot.pose(q).gap)
        reached = valid and math.dist(target, q) < 0.01
        contacts += gap <= 0
        small_gap += gap < MARGIN
        arrived += reached
        failed += not valid
        completed += reached and gap >= MARGIN
    times.sort()
    return dict(
        episodes=len(targets),
        overlap=contacts,
        below_margin=small_gap,
        reached=arrived,
        reached_with_margin=completed,
        fault=failed,
        modified_ticks=interventions,
        ticks=len(times),
        tick_us={
            p: round(times[int((len(times) - 1) * p / 100)] / 1000, 2) for p in (50, 95, 99, 100)
        },
    )


def compare(count, seed):
    robot = openarm()
    spec = robot.spec
    baseline = Model(
        dict(
            joints=spec["joints"],
            capsules=[spec["capsules"][4]],
            planes=[dict(name="far", normal=[0, 0, 1], offset=-99)],
        )
    )
    targets = goals(robot, count, seed)
    return dict(
        python=platform.python_version(),
        machine=platform.machine(),
        count=count,
        seed=seed,
        joint_limits=score(robot, baseline, targets, 0),
        stop_check=score(robot, robot, targets, 0),
        cbf_stop=score(robot, robot, targets, 12),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--count", type=int, default=256)
    parser.add_argument("--seed", type=int, default=7301)
    args = parser.parse_args()
    if args.count < 1:
        parser.error("count must be positive")
    print(json.dumps(compare(args.count, args.seed), indent=2))
