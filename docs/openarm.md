# OpenArm V2 preset and mesh audit

The [example preset](../python/stoplane/data/openarm.json) derives arm transforms and position limits from Enactic's [expanded bimanual URDF](https://github.com/enactic/openarm_description/blob/1717c4fa8948cb8156fb1eea48307f5634a269e2/assets/robot/openarm_v2.0/urdf/example/v2.urdf). The [official documentation](https://docs.openarm.dev/api-reference/description/) describes the joint names and mirroring. This example uses 14 arm axes, left 1–7 then right 1–7. Command limits of 1.8 rad/s and 6 rad/s² are simulation choices. They are not rated limits or validated braking capabilities.

## Proxy coverage and exclusions

The core uses 20 capsules plus a floor. Four fixed capsules cover the six body parts and the stationary arm mounts. Each arm has eight moving capsules. A single envelope covers both pinch fingers throughout their modeled range. The visible meshes are indexed, quantized copies for display. Collision checks in the guard use the capsules.

- The example omits the head camera, mount, cables, payload, extra tools and surrounding cell. Add geometry before relying on any clearance calculation.
- There are 162 monitored pairs. Shapes on the same rigid frame are skipped. The example explicitly ignores within-arm pairs one or two joint indices apart, the chest against the first three joints, and the column against the first two. **Contacts on excluded pairs go undetected.** No left–right pair is exempt.
- A neutral all-zero pose is flagged by the open-finger envelope near the column. A closed gripper can have more clearance than that envelope suggests. The preset starts in an independently clear pose. Refine the proxies or model locked fingers when a conservative result blocks a task.
- The demo's displayed aperture is 0.4 rad for the torso reach and zero for the other cases. The full-travel finger envelopes apply throughout.

## Reproduce the mesh check

From a Stoplane checkout in a fresh Python 3.12 environment, put a local copy of the pinned description package in a separate directory. The following commands fetch the specific files used in the comparison. They write only into a temporary data directory.

```sh
python -m pip install . "pin==4.1.0"
export OPENARM_CHECK="$(mktemp -d)"
python tools/fetch_openarm.py "$OPENARM_CHECK"
python tools/verify_proxies.py "$OPENARM_CHECK/stl"
python tools/verify_demo.py "$OPENARM_CHECK/v2.urdf" "$OPENARM_CHECK/stl"
```

[verify_proxies.py](../tools/verify_proxies.py) checks every vertex of 26 pinned collision meshes against its assigned capsule. For fingers it samples 65 angles and deducts an upper bound on the intervening arc displacement. The smallest remaining radial slack was 1.11 mm. A convex capsule containing the vertices contains their triangles. This check says nothing about parts absent from the model.

[verify_demo.py](../tools/verify_demo.py) replays the joint samples through Pinocchio and Coal. It tests 239 triangle-mesh pairs corresponding to the capsule pair policy, excluding the analytic floor. Each count is the number of states with at least one intersection among 241 samples, including the initial state.

| Motion | Joint limits | CBF + stop |
| --- | ---: | ---: |
| Passing arms | 20 | 0 |
| Arm and torso | 5 | 0 |
| Independent motions | 0 | 0 |
| Policy dropout | 0 | 0 |

These selected demonstrations illustrate specific failure modes. The mesh replay checks discrete states. It cannot prove continuous mesh clearance. The [seeded study](verification.md) reports a wider sample of goals.

To regenerate the committed assets intentionally, run `python tools/openarm.py "$OPENARM_CHECK/v2.urdf"` and `python tools/pack_meshes.py "$OPENARM_CHECK/stl"` in the checkout. See [NOTICE](../NOTICE) for attribution.
