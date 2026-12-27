"""Compare Stoplane to Pinocchio kinematics and independent SciPy optimization."""

# SPDX-License-Identifier: Apache-2.0
import argparse
import json
from dataclasses import asdict, dataclass
from itertools import combinations, product
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import pinocchio as pin
from scipy.optimize import Bounds, LinearConstraint, linprog, lsq_linear, minimize
from stoplane import Barrier, Dynamics, from_urdf

# Parent, link, joint type, xyz, rpy, axis, symmetric position bound.
CHAIN = [
    ("root", "yaw", "revolute", "0 0 .48", ".01 .05 .07", "0 0 1", 1.5),
    ("yaw", "ls", "revolute", "0 .21 .06", ".12 0 .03", "0 0 1", 1.7),
    ("ls", "lp", "prismatic", ".13 .01 0", "0 .03 0", "1 0 0", 0.09),
    ("lp", "le", "revolute", ".06 0 0", ".05 .2 0", "0 1 0", 1.7),
    ("yaw", "rs", "revolute", "0 -.21 .06", "-.12 0 .03", "0 0 1", 1.7),
    ("rs", "rp", "prismatic", ".13 -.01 0", "0 -.03 0", "1 0 0", 0.09),
    ("rp", "re", "revolute", ".06 0 0", "-.05 -.2 0", "0 1 0", 1.7),
]
LIMIT = np.array([row[-1] for row in CHAIN])
CAPSULES = {
    "root": {"a": [0, 0, 0.2], "b": [0, 0, 0.56], "radius": 0.1},
    "le": {"a": [0.02, -0.01, -0.03], "b": [0.23, 0, 0.02], "radius": 0.055},
    "re": {"a": [0.01, 0.02, 0.01], "b": [0.24, -0.03, -0.01], "radius": 0.04},
}
NORMAL = np.array([0.012, 0.034, 1.0])
NORMAL /= np.linalg.norm(NORMAL)
OFFSET = 0.225
MARGIN = 0.012
FRAME = pin.LOCAL_WORLD_ALIGNED


def fixture():
    links = ["root", *(row[1] for row in CHAIN)]
    xml = ['<robot name="barrier_check">']
    for name in links:
        xml.append(f"""
        <link name="{name}"><inertial>
          <mass value="0.5"/><origin xyz=".03 0 .02"/>
          <inertia ixx=".008" ixy="0" ixz="0" iyy=".009" iyz="0" izz=".01"/>
        </inertial></link>""")
    for parent, child, kind, xyz, rpy, axis, limit in CHAIN:
        xml.append(f"""
        <joint name="j_{child}" type="{kind}">
          <parent link="{parent}"/><child link="{child}"/><axis xyz="{axis}"/>
          <origin xyz="{xyz}" rpy="{rpy}"/>
          <limit lower="{-limit}" upper="{limit}" velocity="1.5" effort="12"/>
        </joint>""")
    with TemporaryDirectory() as tmp:
        path = Path(tmp) / "fixture.urdf"
        path.write_text("".join(xml) + "</robot>", encoding="utf-8")
        model = from_urdf(
            path,
            acceleration=9.0,
            capsules={k: [v] for k, v in CAPSULES.items()},
            exclude_links=set(links) - CAPSULES.keys(),
            planes=[{"name": "table", "normal": NORMAL.tolist(), "offset": OFFSET}],
        )
        reference = pin.buildModelFromUrdf(str(path))
    if model.names != tuple(f"j_{row[1]}" for row in CHAIN) or model.pairs != 5:
        raise RuntimeError("Unexpected joint order or pair count")
    return model, reference


@dataclass
class Point:
    x: np.ndarray
    v: np.ndarray
    bias: np.ndarray
    jacobian: np.ndarray


def kinematics(reference, data, order, q, v):
    """World endpoint states at zero acceleration. q and v use Pinocchio order."""
    pin.computeJointJacobians(reference, data, q)
    pin.forwardKinematics(reference, data, q, v, np.zeros_like(v))
    pin.updateFramePlacements(reference, data)
    shapes = {}
    for link, cap in CAPSULES.items():
        i = reference.getFrameId(link, pin.BODY)
        pose = data.oMf[i]
        velocity = pin.getFrameVelocity(reference, data, i, FRAME)
        accel = pin.getFrameClassicalAcceleration(reference, data, i, FRAME)
        jac = pin.getFrameJacobian(reference, data, i, FRAME)[:, order]
        points = []
        for endpoint in ("a", "b"):
            offset = pose.rotation @ np.asarray(cap[endpoint])
            extra = np.cross(velocity.angular, offset)
            points.append(
                Point(
                    pose.translation + offset,
                    velocity.linear + extra,
                    accel.linear
                    + np.cross(accel.angular, offset)
                    + np.cross(velocity.angular, extra),
                    jac[:3] - pin.skew(offset) @ jac[3:],
                )
            )
        shapes[link] = points
    return shapes


def separation(left, right):
    # Solve for both segment parameters independently of the native distance routine.
    a, b = left
    c, d = right
    columns = np.column_stack([b.x - a.x, c.x - d.x])
    delta = c.x - a.x
    fit = lsq_linear(columns, delta, bounds=(0.0, 1.0), method="bvls", tol=1e-13)
    if not fit.success:
        raise RuntimeError(fit.message)
    vector = delta - columns @ fit.x
    distance = np.linalg.norm(vector)
    return vector / max(distance, 1e-100), distance


def rows(shapes, omega, activation, dynamics):
    """Rebuild halfspaces A @ acceleration >= b and measure the current gap."""
    matrix, rhs, gaps = [], [], []

    def constrain(n, p, q, offset):
        h = n @ (q.x - p.x) - offset - MARGIN
        velocity = n @ (q.v - p.v)
        bias = n @ (q.bias - p.bias)
        matrix.append(n @ (q.jacobian - p.jacobian))
        rhs.append(-bias - 2 * omega * velocity - omega**2 * h)

    for first, second in combinations(shapes, 2):
        left, right = shapes[first], shapes[second]
        n, distance = separation(left, right)
        radii = CAPSULES[first]["radius"] + CAPSULES[second]["radius"]
        gaps.append(distance - radii)
        if gaps[-1] <= activation + MARGIN:
            for a, b in product(left, right):
                constrain(n, a, b, radii)

    origin = Point(np.zeros(3), np.zeros(3), np.zeros(3), np.zeros((3, len(LIMIT))))
    for link in ("le", "re"):
        height = OFFSET + CAPSULES[link]["radius"]
        gaps.append(min(NORMAL @ p.x for p in shapes[link]) - height)
        if gaps[-1] <= activation + MARGIN:
            for point in shapes[link]:
                constrain(NORMAL, origin, point, height)

    if dynamics is not None:
        matrix.extend(dynamics.mass)
        matrix.extend(-dynamics.mass)
        rhs.extend(dynamics.lower - dynamics.bias)
        rhs.extend(dynamics.bias - dynamics.upper)
    return np.reshape(matrix, (-1, len(LIMIT))), np.asarray(rhs), min(gaps)


def optimum(nominal, lo, hi, matrix, rhs):
    if np.any(lo > hi):
        return None
    if rhs.size == 0:
        return nominal.clip(lo, hi)
    feasible = linprog(
        np.zeros_like(nominal),
        A_ub=-matrix,
        b_ub=-rhs,
        bounds=list(zip(lo, hi, strict=True)),
        method="highs",
    )
    if feasible.status == 2:
        return None
    if not feasible.success:
        raise RuntimeError(feasible.message)
    result = minimize(
        lambda x: 0.5 * np.sum((x - nominal) ** 2),
        feasible.x,
        jac=lambda x: x - nominal,
        method="SLSQP",
        bounds=Bounds(lo, hi),
        constraints=[LinearConstraint(matrix, rhs, np.inf)],
        options={"maxiter": 500, "ftol": 1e-11},
    )
    if not result.success:
        raise RuntimeError(result.message)
    return result.x


@dataclass
class Results:
    accepted: int = 0
    unresolved_feasible: int = 0
    max_solution_error: float = 0.0
    max_violation: float = 0.0
    max_effort_error: float = 0.0

    def check(self, projection, expected, lo, hi, matrix, rhs, dynamics):
        if expected is None:
            if projection.feasible or projection.torque is not None:
                raise RuntimeError("Returned a command for a blocked or infeasible state")
            return
        if not projection.feasible:
            if projection.status != "iteration_limit" or projection.torque is not None:
                raise RuntimeError(f"Unexpected rejection {projection.status}")
            self.unresolved_feasible += 1
            return
        x = np.asarray(projection.acceleration)
        error = float(np.linalg.norm(x - expected))
        violation = max(np.max(rhs - matrix @ x, initial=0.0), np.max(lo - x), np.max(x - hi))
        if not (error <= 1e-6 and violation <= 1e-7):
            raise RuntimeError(f"QP solution error {error}, primal violation {violation}")
        self.accepted += 1
        self.max_solution_error = max(self.max_solution_error, error)
        self.max_violation = max(self.max_violation, float(violation))
        if dynamics is not None:
            effort = dynamics.mass @ x + dynamics.bias
            delta = float(np.max(np.abs(effort - projection.torque)))
            if not delta <= 1e-10:
                raise RuntimeError(f"Effort error {delta}")
            self.max_effort_error = max(self.max_effort_error, delta)


def run(samples, seed, iterations):
    rng = np.random.default_rng(seed)
    model, reference = fixture()
    data = reference.createData()
    to_pin = np.array([model.names.index(name) for name in reference.names[1:]])
    to_model = to_pin.argsort()
    results = {budget: Results() for budget in iterations}
    blocked = infeasible = 0
    max_gap_error = 0.0
    for trial in range(samples):
        q = rng.uniform(-LIMIT * 0.85, LIMIT * 0.85)
        if trial % 2 == 0:
            q[1], q[4] = rng.uniform(-1.0, -0.1), rng.uniform(0.1, 1.0)
        v = rng.uniform(-1.0, 1.0, len(q)) * rng.uniform(0.02, 1.0)
        nominal = rng.normal(0, 7, len(q))
        omega, dt, activation = rng.uniform(4, 15), rng.uniform(0.002, 0.03), rng.uniform(0.12, 0.4)
        qp, vp = q[to_pin], v[to_pin]
        shapes = kinematics(reference, data, to_model, qp, vp)
        dynamics = None
        if trial % 3:
            mass = pin.crba(reference, data, qp)[np.ix_(to_model, to_model)]
            bias = pin.nonLinearEffects(reference, data, qp, vp)[to_model]
            limit = np.abs(bias) + rng.uniform(0.2, 3, len(q))
            dynamics = Dynamics(mass, bias, -limit, limit)

        lo = np.maximum(np.maximum(-9.0, (-1.5 - v) / dt), -2 * omega * v - omega**2 * (q + LIMIT))
        hi = np.minimum(np.minimum(9.0, (1.5 - v) / dt), -2 * omega * v + omega**2 * (LIMIT - q))
        matrix, rhs, gap = rows(shapes, omega, activation, dynamics)
        checked = model.pose(q, MARGIN)
        error = abs(float(checked.gap) - gap)
        if not (error <= 1e-9 and checked.ok == (gap > MARGIN + 1e-9)):
            raise RuntimeError(f"Geometry mismatch at sample {trial}")
        max_gap_error = max(max_gap_error, float(error))
        if gap <= MARGIN + 1e-9:
            blocked += 1
            expected = None
        else:
            expected = optimum(nominal, lo, hi, matrix, rhs)
            infeasible += expected is None

        for budget, stats in results.items():
            barrier = Barrier(
                model, dt=dt, margin=MARGIN, omega=omega, iterations=budget, activation=activation
            )
            actual = barrier.project(q, v, nominal, dynamics=dynamics)
            try:
                stats.check(actual, expected, lo, hi, matrix, rhs, dynamics)
            except RuntimeError as error:
                raise RuntimeError(f"Sample {trial}, iteration budget {budget}: {error}") from error
    return {
        "seed": seed,
        "samples": samples,
        "blocked": blocked,
        "infeasible": infeasible,
        "feasible": samples - blocked - infeasible,
        "max_gap_error": max_gap_error,
        "iterations": {k: asdict(v) for k, v in results.items()},
    }


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--samples", type=int, default=1200)
    cli.add_argument("--seed", type=int, default=2997)
    cli.add_argument("--iterations", type=int, nargs="+", default=[80, 160, 4096])
    args = cli.parse_args()
    if args.samples < 1 or args.seed < 0 or not all(1 <= i <= 4096 for i in args.iterations):
        cli.error("Require positive samples, a non-negative seed and iteration budgets 1..4096")
    print(json.dumps(run(args.samples, args.seed, args.iterations), indent=2, allow_nan=False))
