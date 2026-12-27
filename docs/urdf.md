# Bring your own URDF

`stoplane.from_urdf` reads an expanded local URDF and builds a fixed-base [Model](../python/stoplane/model.py) with the same collision queries as the OpenArm preset. Import once, outside the servo loop. All lengths are metres, angles are radians and times are seconds. The importer uses the Python standard library and Stoplane's native model.

## A collision between valid endpoints

Save this file as `slides.urdf`. The left slide can cross a stationary torso. The right slide serves a different work area.

```xml
<robot name="slides">
  <link name="torso">
    <collision><geometry><cylinder radius="0.1" length="1"/></geometry></collision>
  </link>
  <link name="left">
    <collision><geometry><sphere radius="0.05"/></geometry></collision>
  </link>
  <link name="right">
    <collision><geometry><sphere radius="0.05"/></geometry></collision>
  </link>
  <joint name="left_slide" type="prismatic">
    <parent link="torso"/><child link="left"/>
    <origin xyz="-0.5 0 0"/><axis xyz="1 0 0"/>
    <limit lower="0" upper="1" velocity="0.5" effort="20"/>
  </joint>
  <joint name="right_slide" type="prismatic">
    <parent link="torso"/><child link="right"/>
    <origin xyz="0.5 0.5 0"/><axis xyz="-1 0 0"/>
    <limit lower="0" upper="1" velocity="0.5" effort="20"/>
  </joint>
</robot>
```

```python
from stoplane import from_urdf

robot = from_urdf("slides.urdf", acceleration=1.0)
start = robot.ordered({"right_slide": 0.0, "left_slide": 0.0})
end = robot.ordered({"right_slide": 0.2, "left_slide": 1.0})
assert robot.pairs == 3
assert robot.pose(start).ok and robot.pose(end).ok
check = robot.sweep(start, end)
assert not check.ok
print(check.names, check.issue, check.u)
# ('torso:0', 'left:0') clearance 0.5
```

`check.u` identifies the sampled violation along the joint-space line. The first contact may occur earlier. Calling `sweep` does not generate a timed trajectory.

## Adapting a hardware description

1. Export Xacro as a single URDF. Use a common root for the body, both arms, attached tools and static obstacles. A moving torso must be included in the tree and in the measured state.
2. Review the joint order in `robot.names`. The importer walks depth first in the order of sibling joints in the XML. Map observations by name with `robot.ordered(...)`.
3. Choose measured operating limits. `acceleration` and `speed` accept a scalar or a joint-name mapping. The tightest supplied and URDF limits apply. Set per-axis limits for mixed revolute and prismatic chains. The importer reads finite velocity bounds, takes the smaller of acceleration and deceleration bounds, and leaves torque, jerk and controller dynamics to the caller.
4. Inspect `robot.spec["capsules"]` and check known poses and paths. The importer never infers a contact exemption from a single pose. A negative home gap often comes from conservative envelopes around adjoining links.
5. Keep verified exemptions and custom geometry under version control. Recheck them after changing payload, camera mounts, fingers, tooling or calibration.

| Keyword | Meaning |
| --- | --- |
| `locked={"grip": 0.2}` | Freeze a moving joint at a known coordinate. Mimic joints follow a locked source, including the URDF multiplier and offset. Rebuild when the locked position changes. |
| `continuous={"roll": (-6.0, 6.0)}` | Require a finite range for each active continuous joint. Supply unwrapped coordinates. |
| `home={"slide": 0.1, ...}` | Set every active coordinate by name. The default is zero clipped to the joint range. Verify clearance separately. |
| `packages={"arm_description": "/opt/arm_description"}` | Map URDF package names to explicit local directories for `package://` paths. |
| `capsules={"palm": [{"a": [0, 0, 0], "b": [0, 0, -0.08], "radius": 0.05}]}` | Replace **all** collision geometry on this link. Endpoints use the URDF link frame. An optional `name` must be unique. |
| `ignore=[("housing", "shaft")]` | Disable all shape pairs between the two named **links**. Use only for reviewed pairs. |
| `exclude_links=["fixture_marker"]` | Omit that link's geometry. Its transform and children remain in the tree. |
| `planes=[{"name": "table", "normal": [0, 0, 1], "offset": 0.1}]` | Require moving surfaces to stay above a world plane with the requested clearance. The normal is normalized before applying the offset. |

The reader follows [URDF's frame and geometry conventions](https://github.com/ros/urdfdom#urdf-versioning). Fixed and locked joints collapse into the nearest active ancestor or the world. A moving torso changes both arms in the same tree. Shapes attached to one rigid frame are excluded from checks against one another. Across distinct frames, even adjacent links are checked by default.

## Geometry and limitations

- Spheres and URDF 1.1 capsules map directly. A cylinder gets hemispherical end caps. A box gets a segment along its longest dimension and a radius equal to half the diagonal of its transverse face.
- Each mesh yields one capsule. After applying signed scale, the importer centers a line parallel to the longest bounding-box axis, sets its radius to cover every vertex, and retracts the endpoints as far as the end caps permit. A convex capsule containing the vertices contains each triangle. Bent or flat shapes can yield substantial excess volume. Prefer several locally verified proxies when that blocks valid paths.
- Binary and ASCII STL and polygonal OBJ with three-coordinate `v` records are accepted. Relative file paths stay inside the URDF directory. Package paths stay inside their mapped root. Absolute paths, network URLs and unsupported mesh formats are rejected. Supply overrides for missing meshes or convert them offline with units and transforms preserved.
- Each `<collision>` becomes a shape named `link:0`, `link:1`, and so on. Visual and inertial elements add no geometry. A warning identifies visual or inertial links with missing collision geometry. Frame-only links have no volume.
- Use trusted local descriptions with one rooted tree, up to 32 active axes, 64 shapes including planes, and at least one monitored pair. Floating and planar joints, moving mimic joints and closed kinematic loops are unsupported. A frozen gripper is valid only at its specified opening. For moving fingers, use a verified full-travel envelope.

## Cross-check the kinematics

[tools/check_urdf.py](../tools/check_urdf.py) compares two off-axis points on every link with [Pinocchio](https://github.com/stack-of-tasks/pinocchio). The comparison replaces collision shapes with probe points, so it needs only the URDF and accepts up to 64 links. From the repository root, save the [pinned OpenArm V2 file](https://github.com/enactic/openarm_description/blob/1717c4fa8948cb8156fb1eea48307f5634a269e2/assets/robot/openarm_v2.0/urdf/example/v2.urdf) as `v2.urdf` and run the following in a separate virtual environment.

```sh
python -m pip install . "pin==4.1.0"
python tools/check_urdf.py v2.urdf \
  --lock openarm_left_finger_joint1 0.23 \
  --lock openarm_right_finger_joint1 -0.49
```

The default seed 142 checks 150 configurations. On the pinned model this compares 10,800 points across 36 links, including mimicked fingers. The command exits with an error if the maximum position difference exceeds `1e-10` m. This is a numerical consistency test. Verify geometric coverage separately, as in [the OpenArm STL audit](../tools/verify_proxies.py).
