import math
from random import Random

import pytest
from stoplane import Barrier, Dynamics, Model


def test_relative_degree_two_constraint(rail):
    barrier = Barrier(rail(), omega=10)
    # h = .06 m, h_dot = -.25. For a post to the right,
    # -ddq - 2*10*.25 + 10^2*.06 >= 0.
    out = barrier.project([0.53], [0.25], [3.0])
    assert out.feasible and out.status == "barrier" and out.rows == 1
    assert out.acceleration == pytest.approx([1.0])
    assert out.cause.names == ("car", "post") and out.residual < 1e-8
    # Moving away from the same post does not trigger a projection.
    assert barrier.project([0.53], [-0.25], [3.0]).acceleration == (3.0,)


def test_coupled_two_arm_solution_minimizes_change(rail):
    d = rail().spec
    d["joints"].append(dict(d["joints"][0], name="y"))
    d["capsules"][1]["joint"] = "y"
    safety = Barrier(Model(d), omega=10)
    # Relative bound ddq_right - ddq_left >= -1. Project (3,-2) onto it.
    out = safety.project([0.53, 0], [0.15, -0.1], [3.0, -2.0])
    assert out.acceleration == pytest.approx([1.0, 0.0])
    assert out.cause.names == ("car", "post")


def test_centripetal_bias_on_rotating_link():
    # Tool at (0,1), above a y-normal plane. Its radial drift is -v^2.
    robot = Model(
        dict(
            joints=[dict(name="q", axis=[0, 0, 1], lower=-3, upper=3, speed=2, acceleration=6)],
            capsules=[dict(name="hand", joint="q", a=[1, 1, 0], b=[1, 1, 0], radius=0.1)],
            planes=[dict(name="wall", normal=[0, 1, 0], offset=0.86)],
        )
    )
    # h=.03, rate=-.2, drift=-.04, so ddq >= 1.04.
    out = Barrier(robot, omega=10).project([0], [-0.2], [0])
    assert out.acceleration == pytest.approx([1.04])


def test_infeasible_and_invalid_inputs_do_not_return_acceleration(rail):
    b = Barrier(rail())
    for q, v, a in (
        ([0.58], [1], [1]),
        ([1.98], [1], [0]),
        ([0], [2], [1]),
        ([0], [0], [float("nan")]),
        ([0], [], [1]),
        ([0.6], [0], [0]),
    ):
        out = b.project(q, v, a)
        assert not out.feasible and out.torque is None and out.acceleration is None


def test_torque_limits(rail):
    b = Barrier(rail())
    dynamics = Dynamics([[2]], [1], [-3], [4])
    out = b.project([0], [0], [3], dynamics=dynamics)
    assert out.acceleration == pytest.approx([1.5])
    assert out.torque == pytest.approx([4])
    out = b.project([0], [0], [-4], dynamics=dynamics)
    assert out.acceleration == pytest.approx([-2])
    assert out.torque == pytest.approx([-3])
    with pytest.raises(ValueError):
        b.project([0], [0], [0], dynamics=Dynamics([[math.nan]], [1], [-1], [1]))
    with pytest.raises(ValueError):
        b.project([0], [0], [0], dynamics=Dynamics([], [], [], []))
    out = b.project([0], [0], [0], dynamics=Dynamics([[2]], [15], [-1], [1]))
    assert out.status == "infeasible" and out.torque is None


def test_projection_matches_analytic_upper_bound(rail):
    rng = Random(380)
    b = Barrier(rail(), omega=10)
    changed = 0
    for _ in range(500):
        q = rng.uniform(0.48, 0.57)
        v = rng.uniform(-0.5, 0.2)
        u = rng.uniform(-6, 6)
        out = b.project([q], [v], [u])
        expected = min(max(-4, u), 4, 100 * (0.59 - q) - 20 * v)
        assert out.feasible and out.acceleration[0] == pytest.approx(expected, abs=1e-8)
        changed += out.status == "barrier"
    assert changed > 100


def test_solver_budget_exhaustion_rejects(rail):
    b = Barrier(rail(), omega=10, iterations=1)
    out = b.project([0.53], [0.25], [3])
    assert out.status == "iteration_limit" and out.acceleration is None
