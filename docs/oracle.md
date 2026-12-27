# Cross-check the acceleration filter

[tools/check_barrier.py](../tools/check_barrier.py) builds a small bimanual URDF in a temporary directory and compares `Barrier.project` to a separate implementation of the same quadratic program. The fixture includes a rotating torso joint shared by both arms, a prismatic axis on each arm, tilted joint frames, a stationary body capsule and a sloped table. No meshes or robot hardware are required.

## Reproduce the comparison

Run these commands from a checkout in a fresh Python 3.12 virtual environment. Pinocchio and SciPy are optional verification dependencies.

```sh
python -m pip install . "pin==4.1.0" "scipy==1.18.1" "numpy==2.5.5"
OPENBLAS_NUM_THREADS=1 python tools/check_barrier.py \
  --samples 1200 --seed 2997 --iterations 80 160 4096
```

Every iteration budget receives the same positions, velocities, policy accelerations, gains, timesteps and activation distances. Half of the draws bias the shoulders toward each other. Two thirds include instantaneous effort constraints. The fixed seed supports regression testing. The synthetic distribution does not estimate intervention rates on any particular robot.

## What is independently checked

1. [Pinocchio](https://github.com/stack-of-tasks/pinocchio) reads the URDF and supplies frame transforms, Jacobians, velocities and classical accelerations at zero joint acceleration. The comparison transforms these to capsule endpoints, including the centripetal term. For effort-constrained cases, Pinocchio also supplies the inertia matrix and gravity plus velocity bias.
2. [SciPy bounded least squares](https://docs.scipy.org/doc/scipy/reference/generated/scipy.optimize.lsq_linear.html) finds the closest centerline points by solving for the two segment parameters in the unit square. Each active pair gets a separating normal and a constraint for every pair of endpoints. Active table constraints use the table normal.
3. For each projected endpoint gap `h`, the reference requires `h_ddot + 2 ω h_dot + ω² h ≥ 0` with the normal frozen at the current sample. The reference adds joint position barriers, one-step velocity bounds, acceleration limits and any supplied affine effort limits.
4. [HiGHS](https://docs.scipy.org/doc/scipy/reference/optimize.linprog-highs.html) checks linear feasibility. [SLSQP](https://docs.scipy.org/doc/scipy/reference/optimize.minimize-slsqp.html) then minimizes half the squared Euclidean distance to the nominal acceleration. The oracle computes this reference once per feasible input, independently of Stoplane's solver and iteration budget.

## Read the JSON output

| Field | Meaning |
| --- | --- |
| `blocked` | The current configuration fails the clearance check, including numerical slack. |
| `infeasible` | The current configuration passes, but the joint box is empty or the reference linear program is infeasible. |
| `feasible` | A reference solution exists. Each budget partitions these cases into `accepted` and `unresolved_feasible`. |
| `unresolved_feasible` | Stoplane declined to return an acceleration within the iteration budget. This can lead to a conservative stop. |
| `max_gap_error` | Maximum absolute difference in the current minimum surface gap, in metres. |
| `max_solution_error` | Maximum Euclidean distance between accepted and reference acceleration vectors. |
| `max_violation` | Largest positive residual of an original unscaled inequality or box bound across accepted outputs. |
| `max_effort_error` | Maximum absolute difference between a returned effort and the supplied model evaluated at the returned acceleration. |

The script exits with an error on any approval of a blocked or infeasible case, an unexpected rejection status, a reference solver failure or a numerical mismatch. The absolute tolerances are `1e-9` for gap, `1e-6` for acceleration-vector error, `1e-7` for row violation and `1e-10` for effort consistency. Acceleration and residual checks mix SI units across revolute, prismatic and effort rows. They are numerical regression thresholds.

The comparison checks a **local acceleration QP**. Even a feasible solution can leave too little room to stop when the measured approach speed is high. Use separate swept-motion and stopping checks. Geometry containment, timing jitter, tracking error, parameter uncertainty and physical actuator behavior require separate validation.
