import math
from random import Random

import pytest
from stoplane import Model, _core, openarm


def test_crossing_inside_a_linear_segment(rail):
    m = rail()
    assert m.pose([0]).ok and m.pose([1.6]).ok
    check = m.sweep([0], [1.6])
    assert check.issue == "clearance" and check.u == 0.5
    assert check.names == ("car", "post")
    assert check.gap == pytest.approx(-0.2)


def test_off_center_intersection_is_not_skipped(rail):
    m = rail(bar=0.35)
    low = m.sweep([0], [1.8], budget=1)
    assert low.issue == "unresolved" and low.evaluations == 1
    high = m.sweep([0], [1.8], budget=127)
    assert high.issue == "clearance" and high.u == 0.25


def test_tight_clearance_needs_subdivision_and_exhaustion_rejects(rail):
    # Motion parallel to the surface on a constant-clearance rail.
    d = rail().spec
    d["capsules"].pop()
    d["planes"] = [dict(name="ground", normal=[0, 0, 7], offset=-0.125)]
    m = Model(d)
    assert m.pose([0]).gap == pytest.approx(0.025)
    assert m.sweep([-0.3], [0.3], budget=4).issue == "unresolved"
    result = m.sweep([-0.3], [0.3], budget=127)
    assert result.ok and result.evaluations > 1
    assert 0 < result.gap <= 0.025


def test_quadratic_reversal_and_interior_joint_limits(rail):
    assert rail().quadratic([0], [1.6], [0]).issue == "clearance"
    assert rail().quadratic([0], [-4.1], [0]).issue == "position"
    # Control point beyond a stop, but true curve still inside.
    assert rail().quadratic([0], [-3.95], [0]).ok


def test_error_shrinks_joint_bounds_and_gaps(rail):
    assert rail(error=0.02).pose([-1.99]).issue == "position"
    assert rail().pose([0.58], 0.01).ok
    assert rail(error=0.02).pose([0.58], 0.01).issue == "clearance"


@pytest.mark.parametrize("bad", [[float("inf")], [], [0.1, 0.2], [float("nan")]])
def test_invalid_state(rail, bad):
    model = rail()
    assert model.sweep(bad, [0]).issue == "invalid_state"
    assert model.sweep([0], bad).issue == "invalid_state"
    assert model.quadratic([0], bad, [0]).issue == "invalid_state"
    with pytest.raises(ValueError):
        model.forward(bad)


@pytest.mark.parametrize("budget", [0, -1, 8192])
def test_invalid_budget(rail, budget):
    with pytest.raises(ValueError):
        rail().sweep([0], [0], budget=budget)


def test_model_rejects_unsafe_configurations(rail):
    spec = rail().spec
    for key, value in (
        ("type", "continuous"),
        ("axis", [0, 0, 0]),
        ("speed", 0),
        ("error", math.nan),
        ("parent", "x"),
        ("acceleration", math.inf),
        ("bad", 1),
    ):
        bad = rail().spec
        bad["joints"][0][key] = value
        with pytest.raises(ValueError):
            Model(bad)
    with pytest.raises(ValueError, match="ignore"):
        Model(dict(spec, ignore=[["car", "postt"]]))
    with pytest.raises(ValueError, match="pairs"):
        Model(dict(spec, ignore=[["car", "post"]]))
    spec["capsules"][1]["joint"] = "wrong"
    with pytest.raises(ValueError):
        Model(spec)


def test_openarm_and_joint_mapping():
    m = openarm()
    assert m.names == tuple(
        f"openarm_{side}_joint{i}" for side in ("left", "right") for i in range(1, 8)
    )
    assert m.pairs == 162
    assert m.pose(m.home, 0.01).gap == pytest.approx(0.03236950826725)
    assert m.ordered({name: i for i, name in reversed(list(enumerate(m.names)))}) == tuple(
        range(14)
    )
    with pytest.raises(ValueError):
        m.ordered({"x": 0.2})
    world = m.forward([0] * 14)
    assert world[7][0] == pytest.approx((0, 0.1525, 0.477))
    assert world[15][0] == pytest.approx((0, -0.1525, 0.477))
    # Returned data does not mutate the active robot.
    spec = m.spec
    spec["joints"].clear()
    assert len(m.spec["joints"]) == 14


def test_common_rotation_cancels_from_relative_distance():
    spec = dict(
        joints=[
            dict(
                name="spin", axis=[0, 0, 1], lower=-5, upper=5, speed=1, acceleration=1, error=0.2
            ),
            dict(
                name="slide",
                parent="spin",
                axis=[1, 0, 0],
                xyz=[0.21, 0, 0],
                type="prismatic",
                lower=-0.1,
                upper=1,
                speed=1,
                acceleration=1,
            ),
        ],
        capsules=[
            dict(name=name, joint=name, a=[0, 0, 0], b=[0, 0, 0], radius=0.1)
            for name in ("spin", "slide")
        ],
    )
    result = Model(spec).sweep([-4, 0], [4, 0], budget=1)
    assert result.ok and result.gap == pytest.approx(0.01)


def test_sweep_lower_bounds_sampled_revolute_paths():
    rng = Random(7012)
    model = openarm()
    j = model.spec["joints"]
    ok = rejected = 0
    for _ in range(140):
        target = [
            min(a["upper"], max(a["lower"], x + rng.uniform(-1.1, 1.1)))
            for x, a in zip(model.home, j, strict=True)
        ]
        result = model.sweep(model.home, target, 0.005)
        if not result.ok:
            rejected += 1
            continue
        ok += 1
        for k in range(33):
            t = k / 32
            q = [x * (1 - t) + y * t for x, y in zip(model.home, target, strict=True)]
            point = model.pose(q)
            assert point.ok and point.gap + 1e-11 >= result.gap > 0.005
    assert ok > 15 and rejected > 15


def test_quadratic_analytic_rail_oracle(rail):
    rng = Random(10911)
    model = rail()
    accepted = blocked = 0
    for _ in range(1200):
        a, b, c = [rng.uniform(-1.9, 1.9) for _ in range(3)]
        critical = [a, c]
        if (b - a) * (c - b) < 0:
            t = (a - b) / (a - 2 * b + c)
            critical.append(a * (1 - t) ** 2 + 2 * b * t * (1 - t) + c * t * t)
        lo, hi = min(critical), max(critical)
        actual = max(lo - 0.8, 0.8 - hi, 0) - 0.2
        test = model.quadratic([a], [b], [c], 0.02)
        if test.ok:
            accepted += 1
            assert 0.02 < test.gap <= actual + 1e-10
        elif test.issue == "clearance":
            blocked += 1
            assert actual <= 0.02000001
        else:
            assert test.issue == "unresolved"
    assert accepted > 200 and blocked > 200


def test_witness_properties_and_known_degenerate_cases():
    p = (0, 0, 0)
    assert _core.distance(p, p, p, p)[0] == 0.0
    assert _core.distance(p, [1, 0, 0], [0.25, 1, 0], [0.75, 1 + 1e-13, 0])[0] == pytest.approx(1)
    assert _core.distance(p, [1, 0, 0], [0.5, -1, 0], [0.5, 1, 0])[0] == 0.0
    rng = Random(441)
    for _ in range(500):
        a, b, c, d = [[rng.uniform(-1, 1) for _ in range(3)] for _ in range(4)]
        dist, x, y = _core.distance(a, b, c, d)
        assert 0 <= dist <= min(math.dist(a, c), math.dist(b, d)) + 1e-12
        assert dist == pytest.approx(math.dist(x, y), abs=1e-11)
        assert dist == pytest.approx(_core.distance(d, c, a, b)[0], abs=1e-11)
