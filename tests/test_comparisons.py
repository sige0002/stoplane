from pathlib import Path
from runpy import run_path

import pytest

TOOLS = Path(__file__).resolve().parents[1] / "tools"


def test_paired_outcomes_account_for_regressions():
    benchmark = run_path(str(TOOLS / "benchmark.py"))
    result = benchmark["paired_results"](
        [[1], [2], [3], [4]], [True, False, True, False], [False, True, True, False]
    )
    rows = result.pop("goals")
    assert result == dict(gained=1, lost=1, both=1, neither=1)
    assert rows[0] == dict(target=[1], stop_check=True, cbf_stop=False)


def test_paired_rows_match_simulation_totals():
    benchmark = run_path(str(TOOLS / "benchmark.py"))
    report = benchmark["compare"](3, 7301, paired=True)
    rows = report["paired"]["goals"]
    assert len(rows) == 3
    for key in ("stop_check", "cbf_stop"):
        assert sum(row[key] for row in rows) == report[key]["reached_with_margin"]


def test_unmodeled_motion_changes_clearance():
    limits = run_path(str(TOOLS / "stop_limits.py"))
    model = limits["rail"]()
    result = limits["compare_jerk"](model, 20)
    assert (result["eligible"], result["margin_or_closer"], result["contact"]) == (80, 24, 14)
    assert result["from_270_mm"] == pytest.approx(
        dict(guard_m=0.374, immediate_m=0.430, after_coast_m=0.454)
    )
    assert limits["delayed_measurement"](model) == pytest.approx(
        dict(guard_m=0.437, after_unmodeled_motion_m=0.4522)
    )
