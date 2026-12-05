"""R1 infrastructure: run_factorial selectors/overrides, archive guard, and export_kpi_long discovery."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
for _p in (REPO_ROOT, REPO_ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from export_kpi_long import JobDiscoveryError, discover_jobs, filter_jobs  # noqa: E402
from run_factorial import (  # noqa: E402
    factorial_jobs,
    inside_archive,
    parse_overrides,
    parse_seeds,
    select_jobs,
)

from src.batch.runner import _OVERRIDE_ABBREV, make_job  # noqa: E402


def test_parse_seeds_lists_and_ranges() -> None:
    assert parse_seeds(["1001-1004"]) == [1001, 1002, 1003, 1004]
    assert parse_seeds(["1010", "1001-1002", "1002,1005"]) == [1001, 1002, 1005, 1010]
    with pytest.raises(argparse.ArgumentTypeError):
        parse_seeds(["1004-1001"])


def test_parse_overrides_types_and_guards() -> None:
    got = parse_overrides(["beta=0.5", "enable_spillback_gate=false", "queue_sensing=fusion"])
    assert got == {"beta": 0.5, "enable_spillback_gate": False, "queue_sensing": "fusion"}
    assert parse_overrides([]) == {}
    for bad in (["nope=1"], ["beta"], ["beta=1", "beta=2"], ["enable_spillback_gate=maybe"]):
        with pytest.raises(ValueError):
            parse_overrides(bad)
    for crn in ("seed=7", "sim_horizon_s=700", "warmup_s=0", "step_length_s=0.5"):
        with pytest.raises(ValueError, match="paired CRN"):
            parse_overrides([crn])


def test_r1_override_abbreviations_are_reserved() -> None:
    assert (_OVERRIDE_ABBREV["time_to_teleport"], _OVERRIDE_ABBREV["enable_commit_retarget"],
            _OVERRIDE_ABBREV["ssm"]) == ("tt", "r2", "ssm")
    assert len(set(_OVERRIDE_ABBREV.values())) == len(_OVERRIDE_ABBREV)


def test_select_jobs_defaults_are_the_m5_factorial() -> None:
    jobs = factorial_jobs([1001, 1002], 2.0)
    assert select_jobs(jobs) == jobs
    assert select_jobs(jobs, overrides={}) == jobs


def test_select_jobs_filters_and_overrides_change_keys_only_off_default() -> None:
    jobs = factorial_jobs([1001], 2.0, ["testbed_a"])
    sel = select_jobs(jobs, scenarios=["vc_082_single_ev_ped_moderate"], controllers=["GW_RTOS", "B1_FT"])
    assert sorted(j.run_key for j in sel) == ["B1_FT__base", "GW_RTOS__b2"]

    # An override equal to the default is dropped -> archived run keys; off-default -> new keys
    same = select_jobs(sel, overrides={"enable_spillback_gate": True})
    assert same == sel
    new = select_jobs(sel, overrides={"tau_v2x_s": 0.25})
    assert sorted(j.run_key for j in new) == ["B1_FT__tau0.25", "GW_RTOS__b2_tau0.25"]
    # Paired CRN: the route file (and so the seed directory) does not depend on overrides
    assert {j.rou_path("r") for j in new} == {j.rou_path("r") for j in sel}

    with pytest.raises(ValueError, match="unknown scenario"):
        select_jobs(jobs, scenarios=["vc_999_x"])
    with pytest.raises(ValueError, match="unknown controller"):
        select_jobs(jobs, controllers=["B9_Nope"])


def test_inside_archive_guard() -> None:
    assert inside_archive(Path("results") / "m4" / "runs") == Path("results") / "m4"
    assert inside_archive(Path("results") / "m5") == Path("results") / "m5"
    assert inside_archive(Path("results") / "r1" / "tt_off" / "runs") is None
    assert inside_archive(Path("results") / "m50") is None


def _write_record(root: Path, job, **extra) -> None:  # type: ignore[no-untyped-def]
    job.seed_dir(root).mkdir(parents=True, exist_ok=True)
    rec = {"run_key": job.run_key, "controller": job.controller, "testbed": job.testbed,
           "scenario": job.scenario_tag, "saturation": job.saturation, "ev_profile": job.ev_profile,
           "ped_regime": job.ped_regime, "seed": job.seed, "overrides": dict(job.overrides),
           "status": "ok", "flags": []}
    rec.update(extra)
    job.record_path(root).write_text(json.dumps(rec), encoding="utf-8")


def test_discover_jobs_rebuilds_run_keys_from_records(tmp_path: Path) -> None:
    jobs = [make_job("GW_RTOS", "testbed_a", "vc_082", "single_ev", "ped_moderate", 1001, beta=2.0),
            make_job("B1_FT", "testbed_b", "vc_105", "burst_3ev", "ped_los_e", 1002, tau_v2x_s=0.1)]
    for j in jobs:
        _write_record(tmp_path, j)
    found = discover_jobs(tmp_path)
    assert sorted(found) == sorted(jobs)
    assert filter_jobs(found, seeds=[1002]) == [jobs[1]]
    assert filter_jobs(found, controllers=["GW_RTOS"], scenarios=["vc_082_single_ev_ped_moderate"]) == [jobs[0]]

    _write_record(tmp_path, jobs[0], run_key="GW_RTOS__somethingelse")
    with pytest.raises(JobDiscoveryError):
        discover_jobs(tmp_path)
