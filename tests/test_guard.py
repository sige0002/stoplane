import math
import random

import pytest
from stoplane import Barrier, Guard, Model, openarm


def tick(g, q, v, goal, t=0, state_time=None, action_time=None):
    return g.step(
        q,
        v,
        goal,
        now=t,
        state_time=t if state_time is None else state_time,
        action_time=t if action_time is None else action_time,
    )


def test_moving_too_fast_to_stop_is_a_fault(rail):
    # Instantaneous acceleration QP is feasible, but this state is outside
    # the braking envelope. Local QP feasibility cannot license the step.
    m = rail(bar=1.0, acceleration=10)
    assert Barrier(m).project([0.789], [0.2], [0]).feasible
    g = Guard(m)
    r = tick(g, [0.789], [0.2], [0.75])
    assert r.mode == "fault" and r.latched
    assert r.q is r.v is r.acceleration is r.stop is r.path is None
    assert tick(g, [0], [0], [0.1], 0.01).mode == "fault"


def test_stop_after_one_tick_is_checked(rail):
    m = rail()
    # The next q is clear. Another 20 ms coasting and braking would hit the post.
    g = Guard(m, omega=0)
    assert m.pose([0.553], 0.01).ok
    r = tick(g, [0.545], [0.55], [1.0])
    assert r.mode == "brake" and not r.latched
    assert r.cause.issue in ("unresolved", "clearance")
    assert r.stop[0] == pytest.approx(0.545 + 0.55**2 / 8)
    assert r.path.ok and r.v[0] < 0.55


@pytest.mark.parametrize(
    "bad", [[math.nan], [math.inf], [2.1], [], ["bad"], [0, 1], ["1"], [False], {1}, b"0"]
)
def test_invalid_target_latches_a_brake(rail, bad):
    g = Guard(rail())
    r = tick(g, [0], [0.5], bad)
    assert r.valid and r.mode == "brake" and r.latched
    assert r.cause.issue == "invalid_target"
    assert r.q[0] > 0 and 0 < r.v[0] < 0.5
    assert tick(g, r.q, r.v, [0.3], 0.01).latched


@pytest.mark.parametrize(
    "q,v,expected",
    [
        (None, [0], "invalid_state"),
        ([True], [0], "invalid_state"),
        (["0"], [0], "invalid_state"),
        ([0], [], "invalid_state"),
        ([1.2], [math.nan], "invalid_state"),
        ([0], [1.6], "speed"),
        ([0.6], [0], "clearance"),
        ([2.1], [0], "position"),
    ],
)
def test_bad_measurement_fails_closed(rail, q, v, expected):
    g = Guard(rail())
    result = tick(g, q, v, [0])
    assert result.mode == "fault" and result.cause.issue == expected
    assert result.q is None and result.stop is None


@pytest.mark.parametrize(
    "t,s,a,cause",
    [
        (0.01, 0.01, -0.01, "replay"),
        (0.03, 0.03, 0.03, "clock"),
        (0.01, 0.01, 0.011, "clock"),
        (0.01, 0.01, None, "requested"),
    ],
)
def test_time_and_explicit_stop_latch(rail, t, s, a, cause):
    g = Guard(rail())
    tick(g, [0], [0], [0])
    r = tick(g, [0], [0], None if a is None else [0], t, s, a)
    assert r.latched and r.mode == "brake" and r.cause.issue == cause


def test_reset_after_fault_requires_post_fault_sample(rail):
    g = Guard(rail())
    tick(g, [0], [0], [0])
    assert tick(g, [0], [0], [0], 10.0, 0).cause.issue == "stale_state"
    assert not g.reset([0], [0], now=0.01, state_time=0.01)
    assert not g.reset([0], [0], now=10.01, state_time=10.0)
    assert not g.reset([0], [0.3], now=10.02, state_time=10.02)
    assert not g.reset([0.8], [0], now=10.03, state_time=10.03)
    assert g.reset([0], [0], now=10.04, state_time=10.04)
    assert not g.latched
    r = tick(g, [0], [0], [0], 10.05, action_time=10.03)
    assert r.cause.issue == "replay" and r.latched
    assert g.reset([0], [0], now=10.06, state_time=10.06)
    assert not tick(g, [0], [0], [0], 10.07).latched


def test_duplicated_and_future_sensor_times_cannot_drive(rail):
    for state_time in (0.0, 0.02, math.nan):
        g = Guard(rail())
        tick(g, [0], [0], [0])
        assert tick(g, [0], [0], [0], 0.01, state_time).mode == "fault"


def test_tracking_error_stops_both_arms():
    model = openarm()
    g = Guard(model)
    tick(g, model.home, [0] * 14, model.home)
    q = list(model.home)
    q[0] += 0.06
    r = tick(g, q, [0.1] * 14, model.home, 0.01)
    assert r.latched and r.cause.names == ("openarm_left_joint1",)
    assert r.cause.issue == "tracking"
    assert max(abs(v) for v in r.v) < 0.1


def test_brake_holds_after_fractional_tick(rail):
    r = tick(Guard(rail()), [0.0], [0.02], None)
    assert r.q == r.stop
    assert r.v == (0.0,)
    assert r.acceleration_time == r.stop_time == pytest.approx(0.005)
    assert r.q[0] == pytest.approx(0.00005)


def test_synchronized_stop_for_unequal_acceleration_limits(rail):
    d = rail().spec
    d["joints"].append(dict(d["joints"][0], name="y", acceleration=2.0))
    d["capsules"][1]["joint"] = "y"
    g = Guard(Model(d))
    q, v = [0.0, 0.0], [0.2, -0.5]
    for k in range(26):
        r = tick(g, q, v, None, k * 0.01)
        assert r.mode == "brake" and r.latched
        assert r.stop == pytest.approx([0.025, -0.0625], abs=1e-11)
        assert all(abs(x) <= abs(y) + 1e-12 for x, y in zip(r.v, v, strict=True))
        q, v = r.q, r.v
    assert v == pytest.approx([0.0, 0.0])


def test_delayed_command_uses_original_observation_time(rail):
    g = Guard(rail())
    r = tick(g, [0], [0.25], [0.3], 5.0, action_time=4.7)
    assert r.mode == "brake" and r.cause.issue == "stale_target"


def test_randomized_adversarial_step_invariants(rail):
    rng = random.Random(671)
    valid = blocked = 0
    for _ in range(1600):
        g = Guard(rail())
        q = rng.uniform(-1.94, 0.589)
        v = rng.uniform(-1.49, 1.49)
        r = tick(g, [q], [v], [rng.uniform(-2, 2)])
        if not r.valid:
            assert r.q is None and r.latched
            blocked += 1
            continue
        valid += 1
        assert abs(r.acceleration[0]) <= 4.0 + 1.0e-9
        assert abs(r.v[0]) <= 1.5
        assert -2 <= r.q[0] < 0.59 and -2 <= r.stop[0] < 0.59
        assert r.path.ok and r.path.gap > 0.01
        # Independently integrate the piecewise motion to the reported stop.
        x = q
        for dt, a in (
            (r.acceleration_time, r.acceleration[0]),
            (0.0 if r.mode == "brake" else 0.02, 0.0),
            (abs(r.v[0]) / 4.0, -math.copysign(4.0, r.v[0])),
        ):
            for _ in range(8):
                h = dt / 8
                x += v * h + 0.5 * a * h * h
                v += a * h
                assert -2.0 - 1e-11 <= x < 0.59
        assert x == pytest.approx(r.stop[0], abs=1e-11)
        assert abs(v) < 1e-11
    assert valid > 1000 and blocked > 5


@pytest.mark.parametrize(
    "config",
    [
        dict(margin=-0.1),
        dict(dt=0),
        dict(gain=101),
        dict(budget=0),
        dict(state_timeout=-1.0),
        dict(omega=-1),
        dict(activation=math.nan),
        dict(iterations=5000),
    ],
)
def test_invalid_config_rejected(rail, config):
    with pytest.raises(ValueError):
        Guard(rail(), **config)
