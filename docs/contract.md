# Motion and timing contract

Stoplane assumes a fixed-base kinematic tree with position `q`, velocity `v` and commanded joint acceleration `u`. Use SI units and one monotonic clock. An upstream policy supplies **absolute, unwrapped joint positions**. Convert deltas, gripper commands, normalized actions or Cartesian outputs before calling the guard. Use [model.names](urdf.md) for order. Every axis in a call shares the same timestamp. Supply ordered, one-dimensional numeric vectors. Convert framework tensors to CPU arrays or lists first. A Python guard rejects strings, booleans, sets and mappings for joint vectors.

## Three interfaces

| Interface | Assumptions | Output |
| --- | --- | --- |
| `Model.pose`, `sweep`, `quadratic` | A configuration, straight joint line, or quadratic Bézier curve | Position limits and geometric clearance over the supplied path |
| `Barrier.project` | Current state and a nominal joint acceleration | An instantaneous acceleration projection and optional effort |
| `Guard.step` | Measured current state, target, clock and constant acceleration over the next tick | Checked reference, including the path to a modeled stop |

Only the second interface accepts a dynamics matrix. The guard checks kinematics. Its trajectory does not inherit effort limits from a separate call to the barrier. Any change in timing, path or actuator saturation requires separate validation.

## The acceleration projection

For each nearby capsule pair, freeze the current separating direction `n` pointing from A to B. A capsule is a segment plus a ball. For each of the four endpoint combinations define

```text
h     = n · (pB - pA) - rA - rB - padding - margin
h_dot = n · (vB - vA)
h_ddot = n · ((JB - JA) u + biasB - biasA)
```

Here `bias` is the endpoint acceleration at zero commanded joint acceleration, including centripetal and Coriolis terms. With a plane, project the two endpoints onto the plane's inward normal. Recompute all geometry and directions at every tick. Using endpoints avoids differentiating a switch in the closest pair of segment features. A shared rotating parent can make this local, frozen-axis condition conservative.

The QP minimizes `0.5 ||u - u_nom||²` subject to

```text
h_ddot + 2 omega h_dot + omega² h >= 0
-a_max <= u <= a_max
-v_max <= v + dt u <= v_max
```

Apply the same second-order inequality to both sides of each position interval. When supplied, append `lower <= mass @ u + bias <= upper`. This requires valid, current rigid-body terms in the same joint order. Distances beyond `margin + activation` skip the local barrier. They remain in the guard's swept checks.

The native solver uses a dual active set, starts from the exact joint-box projection and recomputes a small QR with reorthogonalization. The iteration cap applies to active-set pivots. A numerical rank problem or exhausted budget returns `iteration_limit`. Explicit contradictory box or individual row bounds return `infeasible`. Both withhold acceleration and torque. See the [independent QP validation](oracle.md).

**Feasible means the sampled QP has a solution.** A continuous-time exponential barrier argument would also need suitable initial conditions including `h_dot + omega h >= 0`, continuous enforcement and a consistent barrier function. A frozen direction, changing active set, finite sampling and model errors invalidate any automatic guarantee of that kind. The independent swept check addresses a narrower question about a specific proposed path.

```python
from stoplane import Barrier, Dynamics, from_urdf

robot = from_urdf("examples/slides.urdf", acceleration=1.0)
barrier = Barrier(robot, dt=0.01)
# Synthetic two-slide masses and force limits, in SI units.
terms = Dynamics([[2, 0], [0, 1]], [0, 0], [-1, -1], [1, 1])
p = barrier.project([0.1, 0.1], [0, 0], [1, 0], dynamics=terms)
assert p.feasible
print(p.acceleration, p.torque)
```

## From a target to a stop

1. The target error sets a proportional speed demand. A square-root distance law bounds speed so that the tick's trapezoidal displacement and single-axis deceleration fit in the remaining error where possible. The velocity and acceleration box limits that demand.
2. The acceleration barrier proposes a correction. A failed projection triggers an immediate checked braking attempt. `omega=0` on `Guard` disables only the proposal.
3. For end velocity `w`, the next position is `q1 = q + dt (v + w) / 2`. Check the entire quadratic with control points `q`, `q + dt v/2`, `q1`. Analytically check interior joint reversals.
4. Model a delay of `coast` seconds at `w`, then a synchronized constant deceleration to zero in `T = max_i |w_i| / a_max_i`. The endpoint is `q1 + (coast + T/2) w`. All axes slow by the same factor, so the full tail follows one joint-space line. This reserve models coasting after the next tick. Sensor delay and tracking error must be independently bounded.
5. On rejection, try fractions 1/2 through 1/32 between the synchronized braking end velocity and the proposal. Check every alternative independently. Modified alternatives rely on the swept check and can depart from the local CBF inequality. If none pass, check immediate synchronized braking from the measured state. If that also fails, return a latched fault.

`cmd.q` and `cmd.v` are the next reference state. Apply the model's `cmd.acceleration` for `cmd.acceleration_time`, then hold if a brake finishes early. `cmd.stop` and `cmd.stop_time` describe the contingency endpoint and time from the **current** tick. They are diagnostic values. A downstream position servo with its own interpolation may execute a different path.

## Continuous path check

For each endpoint, bound the displacement due to an ancestor revolute joint by a lever-arm upper bound times its absolute excursion. The lever bound sums downstream offsets, possible prismatic travel and the endpoint radius from the link origin. Prismatic motion contributes its absolute excursion. Rigid transforms above both shapes cancel from the relative distance. Independent joint error budgets contribute the same linear bound to pair padding and shrink the permitted position intervals.

At each interval midpoint, compute the current capsule separation and subtract the relative displacement bound. Each quadratic coordinate lies in the convex hull of its three control values. Endpoint displacement bounds also bound the centerline by convexity. If the lower bound exceeds the margin plus 1 nm numerical slack, that pair is complete for the interval. Otherwise split by de Casteljau and recurse on unresolved pairs. The default work limit is 127 midpoint evaluations **per curve**, with depth at most 12. Exhaustion rejects the candidate. Floating-point arithmetic is not interval-certified.

`Check.gap` on a pass is a lower bound for the checked path. On `clearance` it is the padded gap at an offending sample. On `unresolved` it can be a pessimistic bound or absent. `u` refers to the local curve parameter, including the separate tail if it provided the bound. It cannot identify first contact or elapsed time on a nonuniformly traversed tail.

## Timing, failures and reset

| Setting | Default | Meaning |
| --- | ---: | --- |
| `dt` | 0.01 s | Command interval. A gap outside 0.5–1.5 times this value requests a latched brake. |
| `margin` | 0.01 m | Surface clearance after joint error padding |
| `coast` | 0.02 s | Uncontrolled constant-speed reserve after a proposed tick |
| `gain` | 8/s | Position feedback gain, with `gain * dt <= 1` |
| `omega` | 12/s | Repeated barrier pole magnitude |
| `activation` | 0.12 m | Local barrier activation range beyond the margin |
| `iterations` | 80 | QP pivot budget |
| `action_timeout` | 0.15 s | Maximum age of the policy's input observation |
| `state_timeout` | 0.02 s | Maximum measurement age |
| `tracking_limit` | 0.05 rad or m | Per-axis discrepancy to the last issued position |

These defaults support the examples. Determine actual limits from the plant. A tracking threshold is an alarm, not an allowance for continuous tracking error. Use joint `error` in the model for an independently justified envelope. An old measurement is not propagated to the current time by the guard.

| Mode | Meaning |
| --- | --- |
| `track` | Nominal rate-limited step passed |
| `filter` | CBF correction passed |
| `limit` | A reduced candidate passed |
| `brake` | Immediate deceleration or hold. Read `latched` and `cause`. |
| `fault` | No usable command. Python motion fields are `None`. Check `valid()` in C++ before touching motion fields. |

Nonfinite, malformed or out-of-range targets, stale or regressing observations, excessive tracking error and explicit stop requests latch braking. A geometric intervention can recover automatically if a new target leads away. Invalid, repeated or stale measurements, invalid current positions or speeds, collisions and unavailable stopping paths fault. Never substitute zero torque or a previous command for a fault. A separate supervisor must handle missing commands, watchdog failures and loss of power.

A reset needs deliberate operator action, a new measurement after the previous call, speed within `1e-6` on all axes and a valid position. After reset, both the next measurement and the observation for the policy must postdate reset. Call `step` at each tick even while the policy is stuck. Each guard owns mutable streaming state. Use a single writer and keep the referenced C++ model alive and unchanged throughout.
