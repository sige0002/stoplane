import json

import pytest
from stoplane import Model, audit
from stoplane.cli import main
from stoplane.demo import demo, rollout, scenarios

URDF = """<robot name="example">
  <link name="base"><collision><origin xyz=".8 0 0"/>
      <geometry><sphere radius=".1"/></geometry></collision></link>
  <link name="tool"><collision><geometry><sphere radius=".1"/></geometry></collision></link>
  <joint name="x" type="prismatic"><parent link="base"/><child link="tool"/>
    <axis xyz="1 0 0"/><limit lower="-2" upper="2" velocity="1" effort="1"/>
  </joint>
</robot>"""


def test_cli_urdf_roundtrip_and_csv(tmp_path, capsys):
    source = tmp_path / "rail.urdf"
    source.write_text(URDF)
    model = tmp_path / "rail.json"
    cmd = ["import", str(source), "--out", str(model)]
    assert main(cmd) == 2
    assert main([*cmd, "--acceleration", "4"]) == 0
    assert main([*cmd, "--acceleration", "4"]) == 2
    assert Model.load(model).names == ("x",)
    assert main(["inspect", "--model", str(model)]) == 0
    capsys.readouterr()
    csv = tmp_path / "log.csv"
    csv.write_text("time,x\n0,0\n2,1.6\n")
    cmd = ["audit", str(csv), "--model", str(model)]
    assert main(cmd) == 1
    result = json.loads(capsys.readouterr().out)
    assert result["result"]["issue"] == "clearance" and result["time"] == 1
    csv.write_text("x,time\n0,0\n.2,.01\n")
    assert main(cmd) == 1 and json.loads(capsys.readouterr().out)["result"]["issue"] == "speed"
    assert main([*cmd, "--dt", ".1"]) == 2
    csv.write_text("x\n0\n.2\n")
    assert main(cmd) == 0 and json.loads(capsys.readouterr().out)["speed_checked"] is False
    assert main([*cmd, "--dt", ".25"]) == 0


def test_malformed_csv_rejected(tmp_path, rail):
    m = tmp_path / "m.json"
    m.write_text(json.dumps(rail().spec))
    p = tmp_path / "data.csv"
    for text in (
        "",
        "x\n",
        "other\n1",
        "x,x\n.1,.1",
        "time,x\n2,1\n1,1",
        "x,time\n1,inf",
        "x\n1,2",
        "x\ninvalid",
        "x\n\n",
    ):
        p.write_text(text)
        assert main(["audit", str(p), "--model", str(m)]) == 2


def test_audit_reports_first_rejected_segment(rail):
    r = audit(rail(), [[0], [0.1], [1.5], [0.35]])
    assert not r.ok and r.segment == 1 and r.time is None
    assert audit(rail(), [[0.8]], times=[5]).time == 5
    with pytest.raises(ValueError):
        audit(rail(), [[0], [1]], times=[1])


def test_demo_replays(tmp_path, capsys):
    html = tmp_path / "demo.html"
    scores = demo(html, tmp_path)
    for key in ("cross", "body"):
        case = scores[key]
        assert case["baseline"]["minimum_gap_mm"] < 0
        assert case["guard"]["minimum_gap_mm"] >= 10
        assert case["guard"]["final_error_rad"] < 0.001
        assert case["stop"]["final_error_rad"] > 0.1
        assert main(["audit", str(tmp_path / f"{key}-guard.csv")]) == 0
        assert main(["audit", str(tmp_path / f"{key}-baseline.csv")]) == 1
    assert scores["clear"]["guard"]["interventions"] == 0
    assert "stale_target" in scores["loss"]["guard"]["reasons"]
    content = html.read_text()
    assert "__TRACE_DATA__" not in content and "Passing arms" in content
    assert "<script src" not in content and "fetch(" not in content
    capsys.readouterr()
    assert main(["demo", "--json"]) == 0
    assert json.loads(capsys.readouterr().out) == scores


def test_parallel_motion_unchanged_and_expiry_reaches_rest():
    scenes = scenarios()
    assert [f.q for f in rollout(scenes["clear"])] == [
        f.q for f in rollout(scenes["clear"], "baseline")
    ]
    assert rollout(scenes["loss"])[-1].v == (0.0,) * 14
