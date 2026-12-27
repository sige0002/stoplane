"""Exercise the public importer and native geometry together."""

import math
import random
import struct

import pytest
from stoplane.urdf import from_urdf


def robot(tmp_path, text, version="1.2"):
    path = tmp_path / "arms.urdf"
    path.write_text(f'<robot name="arms" version="{version}">{text}</robot>', encoding="utf-8")
    return path


def link(name, geometry='<sphere radius=".05"/>', origin=""):
    return f'''<link name="{name}">
      <collision>{origin}<geometry>{geometry}</geometry></collision>
    </link>'''


def joint(name, parent, child, kind="prismatic", tags="", limits=None):
    if limits is None:
        limits = (
            "" if kind == "fixed" else '<limit lower="-2" upper="2" velocity="1.5" effort="1"/>'
        )
    return f'''<joint name="{name}" type="{kind}">
        <parent link="{parent}"/><child link="{child}"/>{tags}{limits}
    </joint>'''


def simple(geometry='<sphere radius=".05"/>'):
    return link("body") + link("tip", geometry) + joint("slide", "body", "tip")


def test_two_arms_and_torso_have_distinct_monitored_pairs(tmp_path):
    path = robot(
        tmp_path,
        link("body", '<cylinder radius=".1" length="2"/>')
        + link("left")
        + link("right")
        + joint("l", "body", "left", tags='<origin xyz="-.5 0 0"/>')
        + joint("r", "body", "right", tags='<origin xyz=".5 .5 0"/>'),
    )
    model = from_urdf(path, acceleration=4.0)
    assert model.names == ("l", "r")
    assert model.pairs == 3
    assert model.pose([0, 0]).ok
    assert model.pose([1, 0]).ok
    blocked = model.sweep([0, 0], [1, 0])
    assert blocked.issue == "clearance"
    assert blocked.names == ("body:0", "left:0")
    assert blocked.gap == pytest.approx(-0.15)
    assert blocked.u == pytest.approx(0.5)


def test_ignore_links_expand_to_all_shapes_and_explicit_overrides(tmp_path):
    path = robot(
        tmp_path,
        link("root")
        + link("left")
        + link("right", '<mesh filename="missing.stl"/>')
        + joint("l", "root", "left")
        + joint("r", "root", "right"),
    )
    capsules = {"right": [{"a": [0, 0, 0], "b": [0, 0, z], "radius": 0.01} for z in [1, 2]]}
    m = from_urdf(path, acceleration=1, capsules=capsules, ignore=[("root", "right")])
    assert m.pairs == 3
    assert m.spec["ignore"] == [["root:0", "right:0"], ["root:0", "right:1"]]
    pruned = from_urdf(path, acceleration=1, capsules=capsules, exclude_links=["root"])
    assert pruned.pairs == 2
    assert pruned.pose([-0.5, 0.5]).ok
    assert pruned.sweep([-0.5, 0.5], [0.5, -0.5]).issue == "clearance"


@pytest.mark.parametrize("direction", [-1, 1])
def test_fixed_transforms_around_a_pitch_pole(tmp_path, direction):
    path = robot(
        tmp_path,
        link("root")
        + '<link name="mount"/><link name="tool"/>'
        + link("tip", '<capsule radius=".02" length=".4"/>', '<origin xyz=".1 0 0"/>')
        + joint(
            "mount_joint",
            "root",
            "mount",
            "fixed",
            f'<origin xyz="1 2 3" rpy="0 {direction * math.pi / 2} 0"/>',
        )
        + joint("spin", "mount", "tool", "revolute", '<axis xyz="0 0 3"/>')
        + joint("weld", "tool", "tip", "fixed", '<origin xyz=".2 0 0"/>'),
    )
    m = from_urdf(path, acceleration=1.0)
    assert m.names == ("spin",)
    assert m.spec["capsules"][1]["joint"] == "spin"
    rng = random.Random(5287)
    for _ in range(100):
        q = rng.uniform(-2.0, 2.0)
        a, b = m.forward([q])[1]
        for endpoint, z in ((a, -0.2), (b, 0.2)):
            assert endpoint == pytest.approx(
                [1 + direction * z, 2 + 0.3 * math.sin(q), 3 - direction * 0.3 * math.cos(q)],
                abs=1e-13,
            )


def test_locked_mimics_and_depth_first_joint_order(tmp_path):
    path = robot(
        tmp_path,
        link("root")
        + link("wrist")
        + link("f1")
        + link("f2")
        + link("arm")
        + link("other")
        + joint("base", "root", "arm", "revolute", '<axis xyz="0 0 1"/>')
        + joint("right", "root", "other")
        + joint("wrist", "arm", "wrist", tags='<origin xyz=".5 0 0"/>')
        + joint("slave", "wrist", "f2", tags='<mimic joint="grip" multiplier="-1" offset=".01"/>')
        + joint("grip", "wrist", "f1"),
    )
    with pytest.raises(ValueError, match="Mimic"):
        from_urdf(path, acceleration=1)
    with pytest.raises(ValueError, match="Inconsistent"):
        from_urdf(path, acceleration=1, locked={"grip": 0.03, "slave": 0.5})
    m = from_urdf(path, acceleration=1, locked={"grip": 0.03})
    assert m.names == ("base", "wrist", "right")
    frames = m.forward([math.pi / 2, 0.2, -0.2])
    assert frames[3][0] == pytest.approx([0, 0.68, 0])
    assert frames[4][0] == pytest.approx([0, 0.73, 0])
    assert frames[5][0] == pytest.approx([-0.2, 0, 0])


def test_quaternion_and_locked_rotation_with_box(tmp_path):
    path = robot(
        tmp_path,
        link("root")
        + '<link name="mount"/>'
        + link("tip", '<box size=".6 .06 .08"/>')
        + joint("yaw", "root", "mount", "revolute", '<axis xyz="0 0 1"/>')
        + joint("slide", "mount", "tip", tags='<origin xyz="1 0 0" quat_xyzw="0 0 1 1"/>'),
    )
    m = from_urdf(path, acceleration=2, locked={"yaw": math.pi / 2})
    assert m.spec["capsules"][1]["radius"] == pytest.approx(0.05)
    a, b = m.forward([0.2])[1]
    assert a == pytest.approx([0.1, 1.0, 0])
    assert b == pytest.approx([-0.5, 1.0, 0])


def test_velocity_acceleration_and_continuous_limits(tmp_path):
    path = robot(
        tmp_path,
        link("root")
        + link("tip")
        + joint(
            "q",
            "root",
            "tip",
            "continuous",
            limits='<limit velocity="3" acceleration="2.5" deceleration="2"/>',
        ),
    )
    with pytest.raises(ValueError, match="continuous"):
        from_urdf(path, acceleration=3)
    m = from_urdf(path, acceleration={"q": 3}, speed=1, continuous={"q": (-4, 3)}, home={"q": 1})
    j = m.spec["joints"][0]
    assert j["type"] == "revolute"
    assert (j["lower"], j["upper"], j["speed"], j["acceleration"]) == (-4, 3, 1, 2)
    assert m.home == (1.0,)


@pytest.mark.parametrize("kind", ["ascii", "binary", "obj"])
def test_scaled_local_mesh_contains_every_vertex(tmp_path, kind):
    points = [(0, 0, 0), (1, 3, -1), (2, 1, 0), (1, 1, 0), (0, 1, 1), (2, 1, 3)]
    file = tmp_path / ("link.obj" if kind == "obj" else "link.stl")
    if kind == "binary":
        header = b"solid misleading".ljust(80, b"\0")
        facets = []
        for tri in (points[:3], points[3:]):
            facets.append(struct.pack("<12x9f2x", *[x for p in tri for x in p]))
        file.write_bytes(header + struct.pack("<I", 2) + b"".join(facets))
    elif kind == "obj":
        file.write_text("".join(f"v {x} {y} {z}\n" for x, y, z in points) + "f 1 2 3\nf 4 5 6\n")
    else:
        data = "solid link\n"
        for tri in (points[:3], points[3:]):
            data += "facet normal 0 0 1\nouter loop\n"
            data += "".join(f"vertex {x} {y} {z}\n" for x, y, z in tri)
            data += "endloop\nendfacet\n"
        file.write_text(data + "endsolid link\n")
    path = robot(
        tmp_path, simple(f'<mesh filename="package://arm/{file.name}" scale="-.1 .2 .1"/>')
    )
    m = from_urdf(path, acceleration=1, packages={"arm": tmp_path})
    a, b = m.forward([0])[1]
    r = m.spec["capsules"][1]["radius"]
    assert a[0] == pytest.approx(-0.1)
    for x, y, z in points:
        # The y-axis is longest. Clamp each y coordinate onto the fitted segment.
        projected = [a[0], min(max(y * 0.2, a[1]), b[1]), a[2]]
        assert math.dist([-0.1 * x, 0.2 * y, 0.1 * z], projected) <= r + 1e-14


@pytest.mark.parametrize(
    "filename,reason",
    [
        ("https://example.com/link.obj", "relative local"),
        ("file:///tmp/tool.stl", "relative local"),
        ("package://unknown/part.stl", "Unknown mesh package"),
        ("package://arm/../part.stl", "escapes"),
        ("../part.obj", "escapes"),
        ("part.dae", "Unsupported mesh"),
        ("missing.obj", "Missing local"),
    ],
)
def test_mesh_resolution_is_local_and_explicit(tmp_path, filename, reason):
    path = robot(tmp_path, simple(f'<mesh filename="{filename}"/>'))
    with pytest.raises(ValueError, match=reason):
        from_urdf(path, acceleration=1, packages={"arm": tmp_path})


def test_visual_only_links_warn_and_do_not_become_collision_geometry(tmp_path):
    path = robot(
        tmp_path,
        simple() + '<link name="sensor"><visual/></link>' + joint("weld", "tip", "sensor", "fixed"),
    )
    with pytest.warns(UserWarning, match="sensor"):
        model = from_urdf(path, acceleration=1)
    assert model.pairs == 1


@pytest.mark.parametrize(
    "text,reason",
    [
        (simple() + '<link name="loose"/>', "one root"),
        (simple() + '<link name="body"/>', "Duplicate link"),
        (simple() + joint("another", "body", "tip"), "Multiple incoming"),
        (simple() + joint("bad", "tip", "missing"), "Unknown link"),
        (simple() + joint("loop", "tip", "body"), "one root"),
        (simple() + link("a") + link("b") + joint("x", "a", "b") + joint("y", "b", "a"), "cycle"),
        (simple().replace('type="prismatic"', 'type="floating"'), "Unsupported joint"),
        (simple().replace("<limit ", '<axis xyz="0 0 0"/><limit '), "Invalid axis"),
        (simple().replace('upper="2"', 'upper="inf"'), "Invalid upper"),
        (simple().replace('velocity="1.5"', ""), "Missing velocity"),
        (simple('<box size="1 -2 3"/>'), "Invalid box"),
        (simple('<sphere radius=".1"/><box size="1 2 3"/>'), "one collision"),
        (simple('<ellipsoid size="1 2 3"/>'), "Unsupported collision"),
        (
            simple().replace("<collision>", '<collision><origin rpy="0 0 0" quat_xyzw="0 0 0 1"/>'),
            "only one",
        ),
        (simple() + '<xacro:macro xmlns:xacro="http://www.ros.org/wiki/xacro"/>', "Xacro"),
    ],
)
def test_invalid_urdf_fails_loudly(tmp_path, text, reason):
    with pytest.raises(ValueError, match=reason):
        from_urdf(robot(tmp_path, text), acceleration=1)


@pytest.mark.parametrize(
    "kwargs,reason",
    [
        ({"locked": {"slide": 3}}, "outside limits"),
        ({"locked": {"typo": 0}}, "Unknown locked"),
        ({"speed": {"body": 2}}, "Unknown or inactive"),
        ({"continuous": {"slide": (-3, 3)}}, "Unknown continuous"),
        ({"home": {"slide": 5}}, "Home outside"),
        ({"ignore": [("body", "unknown")]}, "Invalid ignored"),
        ({"capsules": {"tip": []}}, "Empty proxy"),
        ({"exclude_links": ["tip", "missing"]}, "Unknown or conflicting"),
    ],
)
def test_invalid_customizations(tmp_path, kwargs, reason):
    with pytest.raises(ValueError, match=reason):
        from_urdf(robot(tmp_path, simple()), acceleration=1, **kwargs)


def test_envelopes_contain_irregular_mesh_vertices_after_joint_and_mesh_transforms(tmp_path):
    rng = random.Random(123)
    path = robot(
        tmp_path,
        link("body")
        + link(
            "tip",
            '<mesh filename="tip.obj" scale="-.02 .1 .03"/>',
            f'<origin rpy="{math.pi / 2} 0 0" xyz=".07 .08 .03"/>',
        )
        + joint("slide", "body", "tip"),
    )
    for _ in range(12):
        points = [[rng.uniform(-1, 1) for _ in range(3)] for _ in range(500)]
        (tmp_path / "tip.obj").write_text("".join(f"v {x} {y} {z}\n" for x, y, z in points))
        m = from_urdf(path, acceleration=1)
        a, b = m.forward([0.5])[1]
        radius = m.spec["capsules"][1]["radius"]
        for x, y, z in points:
            # A positive quarter turn about x carries the longest axis from y to z.
            p = (0.57 - 0.02 * x, 0.08 - 0.03 * z, 0.03 + 0.1 * y)
            assert math.dist(p, (a[0], a[1], min(max(p[2], a[2]), b[2]))) <= radius


def test_explicit_acceleration_and_deceleration_have_different_meanings(tmp_path):
    path = robot(tmp_path, simple().replace("<limit ", '<limit deceleration="2" '))
    with pytest.raises(ValueError, match="Missing acceleration"):
        from_urdf(path, acceleration={})
    assert from_urdf(path, acceleration=3).spec["joints"][0]["acceleration"] == 2


def test_mesh_symlink_may_not_escape_package(tmp_path):
    package = tmp_path / "package"
    package.mkdir()
    original = tmp_path / "tool.obj"
    original.write_text("v 1 2 3\nv 0 0 0\nv 1 0 0\n")
    try:
        (package / "tool.obj").symlink_to(original)
    except OSError:
        pytest.skip("Symlinks unavailable")
    path = robot(tmp_path, simple('<mesh filename="package://arm/tool.obj"/>'))
    with pytest.raises(ValueError, match="escapes"):
        from_urdf(path, acceleration=1, packages={"arm": package})


@pytest.mark.parametrize(
    "content,reason",
    [
        (b"facet", "Invalid STL"),
        (b"solid test\nvertex 0 0 0\nendsolid test\n", "Incomplete triangles"),
        (b"solid test\nendsolid test\n", "Empty mesh"),
        (
            b"\x00" * 80 + struct.pack("<I12x9f2x", 1, 1, 2, 3, 2, 3, math.nan, 4, 1, 1),
            "Invalid mesh vertex",
        ),
    ],
)
def test_corrupt_stl_never_disappears_silently(tmp_path, content, reason):
    (tmp_path / "tool.stl").write_bytes(content)
    path = robot(tmp_path, simple('<mesh filename="tool.stl"/>'))
    with pytest.raises(ValueError, match=reason):
        from_urdf(path, acceleration=1)
