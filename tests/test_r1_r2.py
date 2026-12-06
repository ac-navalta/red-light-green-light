"""R1 P2: R2 commit-point retargeting flag/counter, A3_NoR2, and the --b1-root T_settle lookup."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
for _p in (REPO_ROOT, REPO_ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from run_factorial import factorial_jobs  # noqa: E402

from src.analysis.kpis import ALL_KPIS, collect_kpi_rows  # noqa: E402
from src.batch.runner import _write_json_atomic, make_job  # noqa: E402
from src.controllers import (  # noqa: E402
    ALL_CONTROLLER_NAMES,
    CONTROLLER_NAMES,
    CONTROLLER_REGISTRY,
    R1_CONTROLLER_NAMES,
)
from src.controllers.backend import ControllerRunConfig  # noqa: E402
from src.kernel.safety_guard import SafetyGuard  # noqa: E402
from src.kernel.schemas import SignalIndication  # noqa: E402


def _preempt_through_commit(enable: bool) -> tuple[SafetyGuard, list[str], int]:
    """Background request for phase 1 starts the clearance; an ISR then requests phase 2."""
    guard = SafetyGuard(initial_phase_id=0, initial_elapsed_green_s=10.0, enable_commit_retarget=enable)
    seq = [guard.step(1, dt=1.0).indication.name]  # latches phase 1, YELLOW begins
    while True:
        dec = guard.step(2, dt=1.0, is_preemptive_isr=True)
        seq.append(dec.indication.name)
        if dec.phase_switched:
            assert dec.indication == SignalIndication.GREEN and dec.yellow_allred_check
            return guard, seq, dec.emitted_phase_id


def test_r2_on_retargets_and_counts() -> None:
    guard, seq_on, committed = _preempt_through_commit(True)
    assert committed == 2 and guard.r2_retargets == 1


def test_r2_off_commits_latched_phase_with_identical_clearance() -> None:
    _, seq_on, _ = _preempt_through_commit(True)
    guard, seq_off, committed = _preempt_through_commit(False)
    assert committed == 1 and guard.r2_retargets == 0
    assert seq_off == seq_on  # same Yellow + All-Red sequence: nothing shortened in either mode
    assert seq_on.count("YELLOW") >= 3 and seq_on.count("ALL_RED") >= 1


def test_r2_default_is_on_and_no_count_without_isr() -> None:
    assert SafetyGuard().enable_commit_retarget is True
    assert ControllerRunConfig().enable_commit_retarget is True
    guard = SafetyGuard(initial_phase_id=0, initial_elapsed_green_s=10.0)
    guard.step(1, dt=1.0)
    while not guard.step(2, dt=1.0, is_preemptive_isr=False).phase_switched:
        pass  # a non-interrupt request during clearance never retargets
    assert guard.active_phase_id == 1 and guard.r2_retargets == 0


def test_a3_registered_outside_the_m5_design() -> None:
    assert CONTROLLER_NAMES == ("B1_FT", "B2_ActEVP", "B3_FullEVP", "B4_Greedy18s", "B5_SDTLP",
                                "GW_RTOS", "A1_NoDebt", "A2_NoSpillback")
    assert "A3_NoR2" in CONTROLLER_REGISTRY and "A3_NoR2" in R1_CONTROLLER_NAMES
    assert set(ALL_CONTROLLER_NAMES) == set(CONTROLLER_NAMES) | set(R1_CONTROLLER_NAMES)
    cfg = CONTROLLER_REGISTRY["A3_NoR2"]._normalize_run_config(ControllerRunConfig(beta=2.0))  # type: ignore[attr-defined]
    assert cfg.enable_commit_retarget is False and cfg.beta == 2.0 and cfg.enable_spillback_gate is True
    assert len(factorial_jobs(list(range(1001, 1031)), 2.0)) == 8640  # M5 job list unchanged
    a3 = factorial_jobs([1011], 2.0, ["testbed_a"], ["A3_NoR2"])
    assert {j.run_key for j in a3} == {"A3_NoR2__b2"} and len(a3) == 18
    with pytest.raises(ValueError):
        factorial_jobs([1011], 2.0, controllers=["A9_Nope"])


def test_r2_override_key() -> None:
    scn = ("testbed_a", "vc_082", "burst_3ev", "ped_los_e")
    assert make_job("B2_ActEVP", *scn, 1011, enable_commit_retarget=True).run_key == "B2_ActEVP__base"
    off = make_job("B2_ActEVP", *scn, 1011, enable_commit_retarget=False)
    assert off.run_key == "B2_ActEVP__r20" and off.run_config_kwargs()["enable_commit_retarget"] is False


def _write(root: Path, job, mean_q: float, clear: list[float], r2: int | None) -> None:  # type: ignore[no-untyped-def]
    job.seed_dir(root).mkdir(parents=True, exist_ok=True)
    _write_json_atomic(job.record_path(root), {"status": "ok", "flags": []})
    ks = {} if r2 is None else {"r2_retargets": r2}
    _write_json_atomic(job.metrics_path(root), {"kernel_summary": ks, "tripinfo": {"ev_duration_mean_s": 1.0}})
    series = [[t, 300.0 if t < 1040 else 90.0] for t in range(600, 1500, 5)]
    _write_json_atomic(job.cross_series_path(root), {
        "cross_street_series_m": series, "cross_street_mean_queue_m": mean_q,
        "ev_clear_times": clear, "irq_trigger_times": [900.0] if clear else []})


def test_r2_kpi_and_b1_baseline_from_extra_root(tmp_path: Path) -> None:
    assert "r2_retargets" in {k.name for k in ALL_KPIS}
    scn = ("testbed_a", "vc_082", "burst_3ev", "ped_los_e")
    a3 = make_job("A3_NoR2", *scn, 1011, beta=2.0)
    b1 = make_job("B1_FT", *scn, 1011)
    exp_root, archive = tmp_path / "exp", tmp_path / "archive"
    _write(exp_root, a3, 300.0, [1000.0], r2=0)
    _write(archive, b1, 100.0, [], r2=None)

    rows = {r["kpi"]: r["value"] for r in collect_kpi_rows([a3], exp_root)}
    assert rows["r2_retargets"] == 0.0 and "t_settle_paired_s" not in rows  # no B1 in exp root
    rows = {r["kpi"]: r["value"] for r in collect_kpi_rows([a3], exp_root, b1_roots=[archive])}
    assert 35.0 <= rows["t_settle_paired_s"] <= 45.0
    # m5-complete runs never recorded the counter: no row, never imputed
    assert "r2_retargets" not in {r["kpi"] for r in collect_kpi_rows([b1], archive)}
