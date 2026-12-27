# Evidence and limits

The demonstrations intentionally include contact and recovery cases. The following tests exercise a wider range of inputs. All results are simulations or numerical checks. The core has not been evaluated on a physical robot.

## Does a filter still reach the goal?

From a checkout with the Python package installed, run

```sh
python tools/benchmark.py --count 256 --seed 7301
```

The benchmark draws independent joint goals biased toward the shared middle and rejects goals whose final pose violates the 10 mm margin. It does not screen the path. All runs use the same initial pose, 100 Hz control, 240 ticks, ideal tracking, a 20 ms coasting reserve and the [OpenArm V2 envelopes](openarm.md). The three controllers share the joint law and acceleration and position limits.

- **Joint limits** monitors only an unreachable plane for reference generation. A separate full model scores the resulting trace.
- **Stop check** also checks the entire candidate and stopping path. It can slow down but has no CBF correction.
- **CBF + stop** projects accelerations, then verifies each step and its contingency path.

A reach requires terminal joint-space L2 error below 0.01 rad. Margin counts use the minimum **sampled** surface gap across all monitored pairs. The controllers with stop checks additionally reject unresolved swept intervals before executing a candidate.

| Method | Sampled overlap | Below 10 mm | Reached | Reached with margin | Faults |
| --- | ---: | ---: | ---: | ---: | ---: |
| Joint limits | 40 | 45 | 256 | 211 | 0 |
| Stop check | 0 | 0 | 208 | 208 | 0 |
| CBF + stop | 0 | 0 | 234 | 234 | 0 |

Twenty-two goals still miss the deadline with the full filter. A local correction can get trapped, follow a poor route or reject motion because an envelope is conservative. Nothing in this benchmark establishes equivalence with a global planner or a hard real-time controller. A differently mounted robot, contact task or scene distribution may produce different results.

## Tick cost

One Linux aarch64 run with CPython 3.12.12, GCC 13.3 and the release build, timed around Python `Guard.step`. Each method ran 61,440 ticks. This includes Python result construction and excludes scene scoring, inference, communications and hardware.

| Method | Median | p95 | p99 |
| --- | ---: | ---: | ---: |
| Stop check | 15.7 µs | 95.5 µs | 226.0 µs |
| CBF + stop | 24.9 µs | 63.1 µs | 169.6 µs |

Each adaptive check discards pairs already bounded over the parent interval. Methods that often stop very close to the boundary can spend more time subdividing intervals. The native test disables allocating C++ `new` during 5,000 calls. These are measurements on one host, with no deadline guarantee.

## Independent calculations

- [Kinematics](urdf.md). Over 150 OpenArm configurations and two points on each of 36 frames, the maximum distance from Pinocchio was 4.61 × 10⁻¹⁶ m in the comparison run.
- [Collision geometry](openarm.md). Check mesh containment and replay 239 mesh pairs with Coal. The sampled result cannot rule out an event between frames.
- [Acceleration QP](oracle.md). Cross-check the mixed revolute/prismatic fixture against independent Pinocchio and SciPy calculations. Run the additional batch with `OPENBLAS_NUM_THREADS=1 python tools/check_barrier.py --samples 10000 --seed 2042 --iterations 80`.

| Seed | Inputs | Blocked at current pose | Infeasible QP | Feasible and accepted | False approvals | Maximum acceleration-vector error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 2997 | 1,200 | 577 | 89 | 534 | 0 | 6.12 × 10⁻¹² |
| 2042 | 10,000 | 4,730 | 805 | 4,465 | 0 | 1.14 × 10⁻⁹ |

Both rows used the default 80-pivot bound. The maximum inequality violation in the second batch was 4.53 × 10⁻¹⁴ in unscaled solver units. A previous cyclic projection implementation reached its iteration budget on 47 of the 534 feasible cases in the first batch. The current implementation uses a dual active set. Independent implementations can still share a modeling error.

## Practical boundary

Keep independent safeguarding, braking and command supervision. Validate stopping under worst-case payload, voltage, delay, thermal state and actuator faults. Validate geometry and tracking envelopes against the actual cell. A functioning hold while powered cannot prevent a fall after power loss. See the [OSHA robotics technical manual on application-specific risk assessments](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4) and the [motion contract](contract.md).
