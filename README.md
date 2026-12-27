# Stoplane

**Can your robot still stop after the next command?**

Stoplane filters joint targets from a learned policy, teleoperator or planner. It checks for collisions between links, against the torso and against the scene, through the next control interval and a backup stop. Bring a URDF, a CSV log or just a C++17 compiler.

[![CI](https://github.com/sige0002/stoplane/actions/workflows/ci.yml/badge.svg)](https://github.com/sige0002/stoplane/actions/workflows/ci.yml)
[日本語](README.ja.md) · [Download demo and source (ZIP)](https://github.com/sige0002/stoplane/archive/refs/heads/main.zip) · [How it works](docs/contract.md) · [Benchmarks](docs/verification.md)

[![OpenArm V2 approaches two distinct goals. One controller crosses the fingers. Stoplane adjusts both arms.](docs/preview.gif)](https://github.com/sige0002/stoplane/archive/refs/heads/main.zip)

Both goals are clear. The fingers collide **on the way there**. In this simulation, an independent triangle-mesh check found contact on 20 of 241 sampled states with joint limits alone, and 0 of 241 with Stoplane. The plot shows the more conservative capsule gaps. [Reproduce the comparison](docs/openarm.md).

**Try without installing.** Download the [ZIP](https://github.com/sige0002/stoplane/archive/refs/heads/main.zip), extract it and open `docs/replay.html` locally. Drag to rotate, scrub the chart and switch between meshes and collision envelopes. Try the torso, independent motion and policy dropout cases. The replay needs no server or network.

## Run locally

With [uv](https://docs.astral.sh/uv/) and a C++17 compiler you can run the demo directly from GitHub.

```sh
uvx --from git+https://github.com/sige0002/stoplane.git stoplane demo --out replay.html
```

For the Python API, install from a checkout in a fresh Python 3.10+ virtual environment.

```sh
python -m pip install .
stoplane demo --out replay.html --csv-dir traces
stoplane audit traces/cross-guard.csv
```

Try `stoplane audit traces/cross-baseline.csv` to see the first rejected segment. The CLI returns 0 for a pass, 1 for a rejected path and 2 for an input error. The Python package has no runtime dependencies beyond the standard library and its native extension. No ROS, GPU, model weights or robot connection needed.

## Check a robot of your own

```python
from stoplane import from_urdf

robot = from_urdf("examples/slides.urdf", acceleration=1.0)
assert robot.pose([0, 0]).ok and robot.pose([1, 0.2]).ok
result = robot.sweep([0, 0], [1, 0.2], margin=0.01)
print(result.issue, result.names, result.u)
# clearance ('torso:0', 'left:0') 0.5
```

The [URDF importer](docs/urdf.md) fits capsules to primitives and local STL or OBJ meshes. Explicitly review adjacent-link exemptions, coordinate order, tool shapes and operating limits. The [same example](examples/slides.csv) works from the terminal.

```sh
stoplane import examples/slides.urdf --acceleration 1 --out slides.json
stoplane inspect --model slides.json
stoplane audit --model slides.json examples/slides.csv
```

The last command intentionally exits 1. CSV columns use joint names in any order. Add `time` in seconds or pass `--dt` to also check segment speeds. Audit assumes linear interpolation between rows.

## Filter a policy

```python
from stoplane import Guard, openarm

robot = openarm()
guard = Guard(robot, dt=0.01, margin=0.01, coast=0.02)
q, v = robot.home, [0.0] * 14
goal = list(q)
goal[2] = 0.45

cmd = guard.step(q, v, goal, now=1.0, state_time=1.0, action_time=0.96)
if not cmd.valid:
    raise RuntimeError(cmd.cause)
print(cmd.mode, cmd.q, cmd.stop, cmd.stop_time)
```

Keep the guard alive. On every tick supply fresh measurements and the **original observation timestamp** for the policy. The [chunk example](examples/policy.py) skips expired rows, compares complete candidates, then simulates an inference stall. A latched brake needs an explicit reset and fresh state at rest. A fault supplies no command.

| You have | Use | What you get |
| --- | --- | --- |
| Joint positions in a log | `audit`, `sweep` | A swept-volume bound or a named joint or pair to inspect |
| One absolute joint target per tick | `Guard.step` | A checked acceleration segment and a synchronized stopping endpoint |
| Several predicted action chunks | `preview`, `Chunk.tick` | Ideal-tracking rollouts and a time-aligned target |
| Nominal joint accelerations | `Barrier.project` | A local second-order control barrier function (CBF) projection, optionally with torque bounds |
| A native control loop | [C++ example](examples/servo.cpp) | Header-only checks with preallocated solver storage |

The CBF uses both bodies' velocities, Jacobians and acceleration bias. The guard separately checks the full curved step, a constant-speed delay and braking to rest. If a bound is inconclusive, it subdivides only unresolved pairs and rejects the candidate on budget exhaustion. Read the [mathematics and timing contract](docs/contract.md) before integrating.

## When does it help?

On a [seeded set of 256 simulated OpenArm reaches](docs/verification.md), **234** reached the goal within 2.4 s while keeping the 10 mm margin, compared with **208** for the stop check alone. The full filter still missed 22 goals. It is a local controller and can get stuck. For a motion planner or a human-contact model, see the [related work](docs/research.md).

Across [two batches of 256 matched goals](docs/verification.md#which-goals-changed), adding the CBF turned 48 misses into successes and lost no previous successes. Both batches assume ideal tracking.

**Check the braking assumptions.** In a [single-slide simulation](docs/verification.md#when-does-the-stop-prediction-change), Guard predicts a stop at 374 mm. Changing only the brake to a jerk-limited profile puts the endpoint at 454 mm, past first contact at 450 mm. A separate example shows how a 19 ms old measurement can pass the timestamp check and still hide 15.2 mm of travel. Run `python tools/stop_limits.py` from an installed checkout. Both cases violate the motion assumptions.

## What if every joint is within its torque limit?

In the [powered stop example](examples/effort.py), a local projection respects every torque bound but still requires **70.18 W** of gross mechanical absorption on a simulated 50 W budget. The example rejects that request. It separately runs [QDDstop](https://github.com/sige0002/qddstop) from the original state and checks linear interpolation of all 351 samples. The payload contributes to inertia. Add its actual shape to the scene before drawing conclusions about clearance.

```sh
python -m pip install git+https://github.com/sige0002/qddstop.git
python examples/effort.py
```

For a feedback loop with variable sample-to-actuation times, [JitterServo](https://github.com/sige0002/jitterservo) can assess the effect of clustered delays on a linear model. These analyses are independent.

**Scope.** This research software has no hardware driver and has not been validated on a physical robot. A mathematical stop assumes the commanded acceleration can be realized. It does not handle power loss, contact forces or a stalled servo process. Use independent protective functions and application-specific validation. [Model limitations](docs/openarm.md) · [Contribute](CONTRIBUTING.md) · [Apache-2.0](LICENSE) · [Attribution](NOTICE)
