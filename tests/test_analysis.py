"""Milestone 4 verification: FHWA replication sizing and KPI collection (no SUMO required)."""

from __future__ import annotations

import json
import math
from pathlib import Path

import pytest

from src.analysis.kpis import collect_kpi_rows
from src.analysis.replication import (
    T_CRIT_PILOT,
    fixed_n_evidence,
    lock_n_per_scenario,
    required_replications,
    size_cells,
    t_critical,
)
from src.batch.runner import _write_json_atomic, make_job


def test_t_critical_matches_rule_constant() -> None:
    assert t_critical(4) == pytest.approx(T_CRIT_PILOT, abs=1e-3)


@pytest.mark.parametrize(
    ("cv", "exp_n_mm", "exp_n"),
    [(0.05, 11, 30), (0.08, 26, 30), (0.10, 41, 41), (0.12, 59, 59), (0.15, 92, 92)],
)
def test_fhwa_reference_checks(cv: float, exp_n_mm: int, exp_n: int) -> None:
    """stats-verification rule reference table: CV 5/8/10/12/15% -> 11/26/41/59/92."""
    mean = 200.0
    n_mm = required_replications(mean=mean, sd=cv * mean)
    assert n_mm == exp_n_mm
    assert max(30, n_mm) == exp_n


def test_ev_wait_absolute_floor_and_undefined_tolerance() -> None:
    # x_bar = 3 s, s = 1 s: relative tol 0.15 s would need N=450; the 1-step floor gives 11.
    assert required_replications(3.0, 1.0) == math.ceil((T_CRIT_PILOT * 1.0 / 0.15) ** 2)
    assert required_replications(3.0, 1.0, abs_floor=1.0) == 11
    assert required_replications(0.0, 0.0, abs_floor=1.0) == 0  # e.g., B3 EV wait identically 0
    assert required_replications(0.0, 0.5) is None              # undefined without a floor


def _rows(values_by_ctrl: dict[str, list[float]], kpi: str, scenario: str = "s1") -> list[dict]:
    rows = []
    for ctrl, vals in values_by_ctrl.items():
        for seed, v in zip((1001, 1002, 1003, 1004), vals):
            rows.append({"testbed": "testbed_a", "scenario": scenario, "controller": ctrl,
                         "kpi": kpi, "seed": seed, "value": v, "status": "ok"})
    return rows


def test_size_cells_and_lock_binding_cell() -> None:
    rows = _rows({"GW_RTOS": [100, 102, 98, 100], "B1_FT": [100, 130, 70, 100]}, "civ_wait_mean_s")
    rows += _rows({"GW_RTOS": [3, 4, 2, 3], "B1_FT": [50, 50, 50, 50]}, "ev_waiting_s")
    cells = size_cells(rows)
    by = {(c.controller, c.kpi): c for c in cells}
    assert by[("GW_RTOS", "ev_waiting_s")].abs_floor == 1.0
    assert by[("GW_RTOS", "ev_waiting_s")].tol == pytest.approx(1.0)
    assert by[("GW_RTOS", "civ_wait_mean_s")].abs_floor == 0.0

    locked = lock_n_per_scenario(cells, expected_controllers=["GW_RTOS", "B1_FT"])
    entry = locked["testbed_a/s1"]
    assert entry["complete"] is True
    assert (entry["binding_controller"], entry["binding_kpi"]) == ("B1_FT", "civ_wait_mean_s")
    b1 = by[("B1_FT", "civ_wait_mean_s")]
    assert entry["N"] == max(30, b1.n_mm) == b1.n_mm  # High-variance cell drives N above 30

    # Missing a controller or a pilot seed blocks locking
    assert lock_n_per_scenario(cells, expected_controllers=["GW_RTOS", "B1_FT", "B4_Greedy18s"])[
        "testbed_a/s1"]["N"] is None
    partial = size_cells([r for r in rows if r["seed"] != 1004])
    assert lock_n_per_scenario(partial)["testbed_a/s1"]["N"] is None


def test_fixed_n_evidence_reports_outliers_and_mixed_ev_wait() -> None:
    """Fixed-N lock evidence: per-KPI N_mm spread, the outlier seed values, zero-inflated EV wait."""
    rows = _rows({"GW_RTOS": [100, 102, 98, 100], "B1_FT": [100, 104, 400, 98]}, "civ_wait_mean_s")
    rows += _rows({"GW_RTOS": [0.0, 40.0, 0.0, 0.0], "B1_FT": [50, 52, 48, 50]}, "ev_waiting_s")
    cells = size_cells(rows)
    ev = fixed_n_evidence(cells, rows, n_fixed=30, top_k=1)
    assert ev["n_fixed"] == 30
    civ = ev["n_mm_by_kpi"]["civ_wait_mean_s"]
    assert civ["n_cells"] == 2 and civ["share_cells_n_mm_le_N"] == 0.5  # GW tiny, B1 gridlock seed huge
    top = ev["largest_cells"]["civ_wait_mean_s"][0]
    assert top["cell"] == "testbed_a/s1/B1_FT" and top["seed_values"]["1003"] == 400.0
    assert ev["ev_waiting_mixed_cells"]["count"] == 1
    assert ev["ev_waiting_mixed_cells"]["cells"] == ["testbed_a/s1/GW_RTOS"]


def test_collect_kpi_rows_paired_t_settle_from_sidecars(tmp_path: Path) -> None:
    scn = ("testbed_a", "vc_082", "burst_3ev", "ped_los_e")
    b1 = make_job("B1_FT", *scn, seed=1001)
    gw = make_job("GW_RTOS", *scn, seed=1001)
    for job, mean_q, clear in ((b1, 100.0, []), (gw, 300.0, [1000.0])):
        sd = job.seed_dir(tmp_path)
        sd.mkdir(parents=True, exist_ok=True)
        _write_json_atomic(job.record_path(tmp_path), {"status": "ok", "flags": []})
        _write_json_atomic(job.metrics_path(tmp_path), {
            "tripinfo": {"ev_duration_mean_s": 250.0, "ev_waiting_time_mean_s": 5.0,
                         "civ_waiting_time_stats": {"mean": 80.0, "p95": 200.0}, "co2_total_kg": 3.0},
            "personinfo": {"ped_waiting_time_stats": {"mean": 30.0}},
            "kernel_summary": {"max_phase_starvation_s": 120.0},
        })
        # GW queue settles back under B1's +5% band (<= 105 m) 40 s after EV clearance
        series = [[t, 300.0 if t < 1040 else 90.0] for t in range(600, 1500, 5)]
        _write_json_atomic(job.cross_series_path(tmp_path), {
            "cross_street_series_m": series, "cross_street_mean_queue_m": mean_q,
            "ev_clear_times": clear, "irq_trigger_times": [900.0] if clear else []})
    rows = collect_kpi_rows([gw], tmp_path)  # B1 baseline found even though B1 not in job list
    got = {r["kpi"]: r["value"] for r in rows}
    assert got["ev_waiting_s"] == 5.0
    assert got["civ_wait_mean_s"] == 80.0
    assert got["max_starvation_s"] == 120.0
    assert got["t_settle_paired_s"] == pytest.approx(40.0, abs=5.0)
    assert "ev_tier1_duration_s" not in got  # Missing values are never imputed
    json.dumps(rows)


def test_tier_kpis_skip_parser_zero_placeholder_when_tier_absent(tmp_path: Path) -> None:
    """The XML parser writes 0.0 for a tier mean when no EV of that tier ran; that is not data."""
    job = make_job("GW_RTOS", "testbed_a", "vc_082", "burst_3ev", "ped_los_e", seed=1001)
    job.seed_dir(tmp_path).mkdir(parents=True, exist_ok=True)
    _write_json_atomic(job.record_path(tmp_path), {"status": "ok", "flags": []})
    _write_json_atomic(job.metrics_path(tmp_path), {"tripinfo": {
        "ev_duration_mean_s": 250.0, "ev_tier1_count": 3, "ev_tier1_duration_mean_s": 250.0,
        "ev_tier2_count": 0, "ev_tier2_duration_mean_s": 0.0, "ev_tier1_waiting_time_mean_s": 4.0,
        "ev_tier2_waiting_time_mean_s": 0.0, "ev_time_loss_mean_s": 90.0, "ev_waiting_count_mean": 1.5,
        "ev_duration_max_s": 260.0, "ev_unfinished_count": 0},
        "queue": {"max_jam_length_m": 180.0, "arterial_max_jam_m": 120.0, "spillback_rate": 0.07}})
    got = {r["kpi"]: r["value"] for r in collect_kpi_rows([job], tmp_path)}
    assert got["ev_tier1_duration_s"] == 250.0 and got["ev_tier1_waiting_s"] == 4.0
    assert "ev_tier2_duration_s" not in got and "ev_tier2_waiting_s" not in got
    assert (got["ev_time_loss_s"], got["ev_waiting_count"], got["ev_duration_max_s"], got["ev_unfinished"]) == (
        90.0, 1.5, 260.0, 0.0)
    assert (got["max_jam_m"], got["arterial_max_jam_m"], got["spillback_rate"]) == (180.0, 120.0, 0.07)
