"""Milestone 4 verification: crash-safe multiprocessing batch engine and dry-run budgeting."""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from src.batch.budget import TimingModel, estimate_budget, load_timing_model, write_calibration
from src.batch.runner import (
    _replace_additional_file,
    _write_private_e2_additional,
    job_status,
    make_job,
    parse_s3_uri,
    read_record,
    run_batch,
    s3_run_files,
    sync_run_to_s3,
)
from src.demand.testbed_registry import resolve_testbed_paths

_SCN = ("testbed_a", "vc_040", "single_ev", "ped_moderate")


def test_make_job_canonical_keys_and_layout(tmp_path: Path) -> None:
    base = make_job("GW_RTOS", *_SCN, seed=1001)
    same = make_job("GW_RTOS", *_SCN, seed=1001, beta=1.0, tau_v2x_s=0.0)  # defaults dropped
    assert base == same
    assert base.config_tag == "base"
    assert base.run_key == "GW_RTOS__base"

    swept = make_job("GW_RTOS", *_SCN, seed=1001, tau_v2x_s=0.25, beta=0.5)
    assert swept.config_tag == "b0.5_tau0.25"  # Sorted, abbreviated, stable
    assert swept != base

    half = make_job("GW_RTOS", *_SCN, seed=1001, step_length_s=0.5)
    assert half.step_length_s == 0.5
    assert half.run_config_kwargs()["step_length_s"] == 0.5
    # Paired CRN: every controller/config of a (scenario, seed) shares one route file
    assert half.rou_path(tmp_path) == make_job("B1_FT", *_SCN, seed=1001).rou_path(tmp_path)
    assert base.seed_dir(tmp_path) == tmp_path / "testbed_a" / "vc_040_single_ev_ped_moderate" / "seed1001"

    with pytest.raises(KeyError):
        make_job("GW_RTOS", *_SCN, seed=1001, not_a_field=1.0)


def test_job_status_resume_semantics(tmp_path: Path) -> None:
    job = make_job("B1_FT", *_SCN, seed=1002)
    assert job_status(job, tmp_path) == "pending"

    job.seed_dir(tmp_path).mkdir(parents=True)
    job.record_path(tmp_path).write_text(json.dumps({"status": "error"}), encoding="utf-8")
    assert job_status(job, tmp_path) == "error"  # Failed attempts are retried

    job.record_path(tmp_path).write_text(json.dumps({"status": "flagged"}), encoding="utf-8")
    assert job_status(job, tmp_path) == "error"  # No metrics.json -> not complete
    job.metrics_path(tmp_path).write_text("{}", encoding="utf-8")
    assert job_status(job, tmp_path) == "done"


def test_parse_s3_uri() -> None:
    assert parse_s3_uri("s3://bucket/some/prefix/") == "s3://bucket/some/prefix"
    assert parse_s3_uri("s3://bucket") == "s3://bucket"
    for bad in ("bucket/prefix", "s3://", "s3:///prefix", "https://bucket/prefix"):
        with pytest.raises(ValueError):
            parse_s3_uri(bad)


def test_sync_run_to_s3_uploads_only_this_runs_files(tmp_path: Path) -> None:
    import subprocess

    job = make_job("GW_RTOS", *_SCN, seed=1001, beta=2.0)
    other = make_job("GW_RTOS", *_SCN, seed=1001, beta=2.5)  # Shares the seed dir; prefix overlaps
    sd = job.seed_dir(tmp_path)
    sd.mkdir(parents=True)
    for name in (f"{job.run_key}.metrics.json", f"{job.run_key}.record.json", "shared.rou.xml",
                 f"{other.run_key}.metrics.json", f"{other.run_key}.tripinfo.xml"):
        (sd / name).write_text("x", encoding="utf-8")
    assert sorted(s3_run_files(job, tmp_path)) == sorted(
        [f"{job.run_key}.metrics.json", f"{job.run_key}.record.json", "shared.rou.xml"]
    )

    calls: list[list[str]] = []

    def fake_run(cmd: list[str], **_kw: object) -> subprocess.CompletedProcess[str]:
        calls.append(cmd)
        return subprocess.CompletedProcess(cmd, 0, "", "")

    assert sync_run_to_s3(job, tmp_path, "s3://bkt/r1/", run=fake_run) == ""
    cmd = calls[0]
    assert cmd[:5] == ["aws", "s3", "sync", str(sd), "s3://bkt/r1/testbed_a/vc_040_single_ev_ped_moderate/seed1001/"]
    assert cmd[cmd.index("--exclude") + 1] == "*"
    includes = [cmd[i + 1] for i, tok in enumerate(cmd) if tok == "--include"]
    assert sorted(includes) == sorted(s3_run_files(job, tmp_path))
    assert not any(other.run_key in inc for inc in includes)

    def failing_run(cmd: list[str], **_kw: object) -> subprocess.CompletedProcess[str]:
        return subprocess.CompletedProcess(cmd, 1, "", "AccessDenied")

    assert "AccessDenied" in sync_run_to_s3(job, tmp_path, "s3://bkt/r1", run=failing_run)


def test_run_batch_s3_sync_requires_aws_cli(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    import src.batch.runner as runner

    monkeypatch.setattr(runner.shutil, "which", lambda _name: None)
    with pytest.raises(RuntimeError, match="AWS CLI"):
        run_batch([make_job("B1_FT", *_SCN, seed=1)], tmp_path, workers=1, s3_sync="s3://bkt/p",
                  log=lambda _m: None)
    with pytest.raises(ValueError):
        run_batch([make_job("B1_FT", *_SCN, seed=1)], tmp_path, workers=1, s3_sync="not-s3",
                  log=lambda _m: None)


def test_stale_emission_sweep_only_touches_completed_runs(tmp_path: Path) -> None:
    from src.batch.runner import sweep_stale_emission_files

    done = make_job("B1_FT", *_SCN, seed=1)
    pending = make_job("B1_FT", *_SCN, seed=2)
    for job in (done, pending):
        job.seed_dir(tmp_path).mkdir(parents=True)
        (job.seed_dir(tmp_path) / f"{job.run_key}.emission.xml").write_text("<partial", encoding="utf-8")
    done.record_path(tmp_path).write_text(json.dumps({"status": "ok"}), encoding="utf-8")
    done.metrics_path(tmp_path).write_text("{}", encoding="utf-8")

    assert sweep_stale_emission_files([done, pending], tmp_path) == 1
    assert not (done.seed_dir(tmp_path) / f"{done.run_key}.emission.xml").exists()
    # A run that never completed keeps its outputs for inspection
    assert (pending.seed_dir(tmp_path) / f"{pending.run_key}.emission.xml").exists()


def test_private_e2_additional_isolates_parallel_detector_output(tmp_path: Path) -> None:
    src_add = resolve_testbed_paths("testbed_a").e2_file
    out = tmp_path / "run.e2.xml"
    dst = _write_private_e2_additional(src_add, tmp_path / "run.e2.add.xml", out)
    files = {el.attrib["file"] for el in ET.parse(str(dst)).getroot().iter() if "file" in el.attrib}
    assert files == {str(out.resolve())}
    n_src = sum(1 for el in ET.parse(str(src_add)).getroot().iter() if el.tag == "laneAreaDetector")
    n_dst = sum(1 for el in ET.parse(str(dst)).getroot().iter() if el.tag == "laneAreaDetector")
    assert n_src == n_dst == 48

    cmd = ["sumo", "--net-file", "n.xml", "--additional-files", str(src_add), "--seed", "1"]
    assert _replace_additional_file(cmd, dst)[4] == str(dst)


def test_budget_estimate_math_and_timing_sources(tmp_path: Path) -> None:
    jobs = [make_job("B1_FT", *_SCN, seed=s) for s in (1001, 1002, 1003)]
    timing = TimingModel(sec_per_run={("testbed_a", 1.0): 100.0}, source={("testbed_a", 1.0): "observed(n=3)"}, contention=1.5)
    est = estimate_budget(jobs, ["done", "pending", "error"], timing, workers=2)
    assert (est.n_done, est.n_pending, est.n_errors_to_retry) == (1, 2, 1)
    # wall = sum(sec)/workers + longest single run = 200/2 + 100 = 200 s
    assert est.est_wall_hours == pytest.approx(200.0 / 3600.0)
    assert est.est_cpu_hours == pytest.approx(200.0 / 3600.0)
    assert "DRY RUN" in est.format_report("t")

    # Calibrated sequential seconds x contention, scaled by 1/step for 0.5 s runs
    calib = write_calibration(tmp_path / "calib.json", {"testbed_a": 80.0})
    model = load_timing_model(tmp_path / "no_runs_yet", calib, contention=1.5)
    assert model.seconds("testbed_a", 1.0) == (pytest.approx(120.0), "calibrated")
    assert model.seconds("testbed_a", 0.5)[0] == pytest.approx(240.0)
    assert model.seconds("testbed_b", 1.0)[1] == "default"

    # Observed parallel runs (workers > 1, n >= 3) take precedence
    for s in (1, 2, 3):
        j = make_job("B1_FT", *_SCN, seed=s)
        j.seed_dir(tmp_path / "runs").mkdir(parents=True)
        j.record_path(tmp_path / "runs").write_text(
            json.dumps({"status": "ok", "workers": 11, "testbed": "testbed_a", "step_length_s": 1.0, "wall_s": 150.0 + s}),
            encoding="utf-8",
        )
    observed = load_timing_model(tmp_path / "runs", calib)
    assert observed.seconds("testbed_a", 1.0) == (pytest.approx(152.0), "observed(n=3)")

    # Pruning keeps full raw logs only for the audit seed
    pruned = estimate_budget(jobs, ["pending"] * 3, timing, workers=1, prune_raw_after_metrics=True, keep_raw_seed=1001)
    full = estimate_budget(jobs, ["pending"] * 3, timing, workers=1, prune_raw_after_metrics=False)
    assert pruned.est_disk_gb < full.est_disk_gb


def test_run_batch_spawn_pool_end_to_end_with_pruning(tmp_path: Path) -> None:
    """Integration: 1 real libsumo run (700 s horizon) through the spawn pool, audit, metrics, prune."""
    root = tmp_path / "runs"
    job = make_job("B1_FT", *_SCN, seed=1002, sim_horizon_s=700.0)
    assert job.config_tag == "h700"
    recs = run_batch([job], root, workers=1, prune_raw_after_metrics=True, keep_raw_seed=1001,
                     manifest_path=tmp_path / "manifest.csv", log=lambda _m: None)
    assert len(recs) == 1
    rec = read_record(job, root)
    assert rec is not None
    assert rec["status"] in {"ok", "flagged"}, rec.get("error")
    assert rec["collisions"] == 0 and rec["safety_violations"] == 0
    assert job_status(job, root) == "done"
    assert job.rou_path(root).exists()
    assert job.cross_series_path(root).exists()
    sd = job.seed_dir(root)
    assert (sd / f"{job.run_key}.kernel_summary.json").exists()
    assert not (sd / f"{job.run_key}.emission.xml").exists()  # Always cleaned after metrics
    assert not (sd / f"{job.run_key}.e2.xml").exists()        # Private detector dump removed
    # Seed 1002 != keep_raw_seed: raw logs pruned whether the run is ok or flagged
    assert rec["pruned_raw"] is True
    for ext in ("tripinfo.xml", "personinfo.xml", "queue.xml", "kernel.csv"):
        assert not (sd / f"{job.run_key}.{ext}").exists()
    assert (sd / f"{job.run_key}.errors.log").exists()  # audit evidence is never pruned
    import csv

    with (tmp_path / "manifest.csv").open(newline="", encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    assert [r["run_key"] for r in rows] == ["B1_FT__h700"]
    assert rows[0]["status"] == rec["status"]

    # Resume: a second invocation finds nothing to do
    assert run_batch([job], root, workers=1, log=lambda _m: None) == []


def test_m5_factorial_runner_reads_fixed_lock_and_reuses_pilot_keys(tmp_path: Path) -> None:
    """M5 jobs come from the M4 lockfiles; the 4 pilot seeds keep the pilot's exact run keys."""
    import sys

    scripts = str(Path(__file__).resolve().parents[1] / "scripts")
    if scripts not in sys.path:
        sys.path.insert(0, scripts)
    from run_factorial import DesignLockError, factorial_jobs, load_design
    from run_pilot import build_jobs as pilot_jobs

    params = tmp_path / "locked_params.json"
    params.write_text(json.dumps({"beta": 2.0}), encoding="utf-8")
    lock = tmp_path / "locked_N.json"
    seeds = list(range(1001, 1031))
    lock.write_text(json.dumps({"lock_mode": "fixed_paired_crn", "N": 30, "seeds": seeds,
                                "beta_gw_rtos": 2.0}), encoding="utf-8")
    got_seeds, beta = load_design(lock, params)
    assert (got_seeds, beta) == (seeds, 2.0)
    jobs = factorial_jobs(got_seeds, beta)
    assert len(jobs) == len(set(jobs)) == 36 * 8 * 30
    pilot = set(pilot_jobs(["testbed_a", "testbed_b"], [1001, 1002, 1003, 1004], 2.0))
    assert len(pilot) == 1152 and pilot <= set(jobs)
    assert {j.config_tag for j in jobs if j.controller in ("GW_RTOS", "A2_NoSpillback")} == {"b2"}

    # Refuses an FHWA-mode lock and a beta that disagrees with locked_params.json
    lock.write_text(json.dumps({"lock_mode": "fhwa_per_scenario", "N": 30, "seeds": seeds,
                                "beta_gw_rtos": 2.0}), encoding="utf-8")
    with pytest.raises(DesignLockError):
        load_design(lock, params)
    lock.write_text(json.dumps({"lock_mode": "fixed_paired_crn", "N": 30, "seeds": seeds,
                                "beta_gw_rtos": 1.0}), encoding="utf-8")
    with pytest.raises(DesignLockError):
        load_design(lock, params)
