"""Two simulated departures from Guard's contract. No hardware interface."""

import argparse
import json
import math

from stoplane import Guard, Model

SPEED = 0.8
ACCEL = 4.0
COAST = 0.02
CONTACT = 0.45
LIMIT = CONTACT - 0.01
EPS = 1e-10  # Count endpoint equality despite floating-point roundoff.


def rail():
    # Match examples/servo.cpp. First contact occurs at 0.55 - 0.04 - 0.06 m.
    return Model(
        dict(
            joints=[
                dict(
                    name="rail",
                    type="prismatic",
                    axis=[1, 0, 0],
                    lower=-1,
                    upper=1,
                    speed=1.2,
                    acceleration=ACCEL,
                )
            ],
            capsules=[
                dict(name="tool", joint="rail", a=[0, 0, 0], b=[0, 0, 0], radius=0.04),
                dict(name="post", a=[0.55, 0, 0], b=[0.55, 0, 0], radius=0.06),
            ],
        )
    )


def braking_distance(jerk):
    # Symmetric acceleration profile, starting and ending at zero acceleration.
    peak = min(ACCEL, math.sqrt(SPEED * jerk))
    duration = SPEED / peak + peak / jerk
    return SPEED * duration / 2


def ruckig_distance(jerk):
    import ruckig as rk

    inp = rk.InputParameter(1)
    inp.control_interface = rk.ControlInterface.Velocity
    inp.current_position = [0]
    inp.current_velocity = [SPEED]
    inp.current_acceleration = [0]
    inp.target_velocity = [0]
    inp.target_acceleration = [0]
    inp.max_velocity = [1.2]
    inp.max_acceleration = [ACCEL]
    inp.max_jerk = [jerk]
    trajectory = rk.Trajectory(1)
    if rk.Ruckig(1).calculate(inp, trajectory) != rk.Result.Working:
        raise RuntimeError("Ruckig failed to calculate the stop")
    return trajectory.at_time(trajectory.duration)[0][0]


def compare_jerk(model, jerk, *, check_ruckig=False):
    distance = braking_distance(jerk)
    if check_ruckig:
        reference = ruckig_distance(jerk)
        if not math.isclose(distance, reference, abs_tol=EPS, rel_tol=0):
            raise ValueError(f"braking distance mismatch: {distance} vs {reference}")
    eligible = margin_or_closer = contact = 0
    example = None
    for mm in range(200, 360):
        q = mm / 1000
        goal = q + 0.1
        immediate = q + distance
        if goal >= LIMIT - EPS or immediate >= LIMIT - EPS:
            continue
        cmd = Guard(model, coast=COAST).step(
            [q], [SPEED], [goal], now=0, state_time=0, action_time=0
        )
        if cmd.mode != "track" or abs(cmd.v[0] - SPEED) > EPS:
            continue
        # Same tick and coast, replace only the final braking profile.
        end = cmd.q[0] + SPEED * COAST + distance
        eligible += 1
        margin_or_closer += end >= LIMIT - EPS
        contact += end >= CONTACT - EPS
        if mm == 270:
            example = dict(guard_m=cmd.stop[0], immediate_m=immediate, after_coast_m=end)
    return dict(
        jerk_m_s3=jerk,
        eligible=eligible,
        margin_or_closer=margin_or_closer,
        contact=contact,
        from_270_mm=example,
    )


def delayed_measurement(model):
    cmd = Guard(model).step([0.357], [SPEED], None, now=1, state_time=0.981, action_time=0.99)
    if cmd.mode != "brake":
        raise RuntimeError(f"expected a requested brake, got {cmd.mode}")
    return dict(guard_m=cmd.stop[0], after_unmodeled_motion_m=cmd.stop[0] + SPEED * 0.019)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ruckig", action="store_true", help="cross-check stopping distances")
    args = parser.parse_args()
    robot = rail()
    report = dict(
        delayed_19_ms=delayed_measurement(robot),
        jerk_limits=[compare_jerk(robot, j, check_ruckig=args.ruckig) for j in (20, 40, 80, 160)],
    )
    if args.ruckig:
        import ruckig

        report["ruckig_checked"] = ruckig.__version__
    print(json.dumps(report, indent=2))
