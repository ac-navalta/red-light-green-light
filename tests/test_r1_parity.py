"""R1 cross-platform parity script: job selection and field-by-field metrics comparison."""

from __future__ import annotations

import math
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "scripts"))

from r1_parity import compare_metrics, flatten, parity_jobs, relative_difference  # noqa: E402


def test_parity_jobs_are_the_8_archived_cells_with_m5_run_keys() -> None:
    jobs = parity_jobs(beta=2.0)
    assert len(jobs) == 8
    assert {j.testbed for j in jobs} == {"testbed_a", "testbed_b"}
    assert {j.scenario_tag for j in jobs} == {"vc_082_single_ev_ped_moderate", "vc_105_burst_3ev_ped_los_e"}
    assert {j.run_key for j in jobs} == {"GW_RTOS__b2", "B1_FT__base"}  # Same keys as the archive
    assert {j.seed for j in jobs} == {1001}


def test_flatten_uses_dotted_leaf_paths_and_keeps_lists_whole() -> None:
    flat = flatten({"a": {"b": 1, "c": {"d": [1, 2]}}, "e": "x"})
    assert flat == {"a.b": 1, "a.c.d": [1, 2], "e": "x"}


def test_relative_difference() -> None:
    assert relative_difference(100.0, 100.0) == 0.0
    assert relative_difference(100.0, 101.0) == 1.0 / 101.0
    assert relative_difference([1.0, 2.0], [1.0, 4.0]) == 0.5
    assert relative_difference([1.0], [1.0, 2.0]) is None  # Shape mismatch
    assert relative_difference("a\\b", "a/b") is None      # Non-numeric
    assert math.isinf(relative_difference(float("nan"), 1.0))


def test_compare_metrics_is_exact_and_reports_missing_fields() -> None:
    archived = {"x": 1.0, "y": {"z": 2.0}, "only_archived": 3}
    fresh = {"x": 1.0, "y": {"z": 2.0000001}, "only_aws": 4}
    rows = {r["field"]: r for r in compare_metrics(archived, fresh)}
    assert rows["x"]["equal"]
    assert not rows["y.z"]["equal"] and 0 < rows["y.z"]["rel_diff"] < 1e-6  # No tolerance
    assert not rows["only_archived"]["equal"] and not rows["only_aws"]["equal"]
    # int vs float with the same numeric value is still a difference in the JSON document
    assert not compare_metrics({"n": 1}, {"n": 1.0})[0]["equal"]
