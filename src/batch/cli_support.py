"""Shared `--dry-run` and `--calibrate-timing` helpers for the M4/M5 batch CLI scripts."""

from __future__ import annotations

import json
from collections import Counter
from collections.abc import Callable, Sequence
from pathlib import Path

from src.batch.budget import (
    DEFAULT_CONTENTION,
    BudgetEstimate,
    estimate_budget,
    load_timing_model,
    write_calibration,
)
from src.batch.runner import RunJob, job_status, read_record, run_batch

DEFAULT_RUNS_ROOT = Path("results") / "m4" / "runs"
DEFAULT_CALIBRATION = Path("results") / "m4" / "timing_calibration.json"


def dry_run_report(
    jobs: Sequence[RunJob],
    root: Path | str,
    workers: int,
    title: str,
    prune_raw_after_metrics: bool,
    keep_raw_seed: int | None,
    calibration_path: Path | str = DEFAULT_CALIBRATION,
    contention: float = DEFAULT_CONTENTION,
) -> BudgetEstimate:
    """Compute and return the dry-run budget without launching any simulation."""
    uniq = sorted(set(jobs))
    statuses = [job_status(j, root) for j in uniq]
    routes_missing: Counter[str] = Counter()
    seen: set[Path] = set()
    for j in uniq:
        rp = j.rou_path(root)
        if rp not in seen:
            seen.add(rp)
            if not rp.exists():
                routes_missing[j.testbed] += 1
    timing = load_timing_model(root, calibration_path, contention=contention)
    est = estimate_budget(
        uniq,
        statuses,
        timing,
        workers=workers,
        prune_raw_after_metrics=prune_raw_after_metrics,
        keep_raw_seed=keep_raw_seed,
        missing_route_files=dict(routes_missing),
    )
    print(est.format_report(title))
    print(f"shared route files to generate: {dict(routes_missing) or 'none'}")
    return est


def calibrate_timing(
    calibration_jobs: Sequence[RunJob],
    root: Path | str,
    calibration_path: Path | str = DEFAULT_CALIBRATION,
    log: Callable[[str], None] = print,
) -> dict[str, float]:
    """Run one job per testbed sequentially (1 worker) and persist measured seconds per run.

    Calibration jobs are ordinary experiment jobs, so their results count toward the batch.
    """
    measured: dict[str, float] = {}
    path = Path(calibration_path)
    if path.exists():
        measured.update(json.loads(path.read_text(encoding="utf-8")).get("sequential_sec_per_run_step1", {}))
    for job in calibration_jobs:
        if job.step_length_s != 1.0:
            raise ValueError("Timing calibration uses step 1.0 s jobs only.")
        rec = read_record(job, root)
        if rec is None or rec.get("status") == "error" or int(rec.get("workers", 1)) != 1:
            run_batch([job], root, workers=1, log=log)
            rec = read_record(job, root)
        if rec is None or rec.get("status") == "error":
            raise RuntimeError(f"Calibration run failed for {job.run_key}: {rec and rec.get('error')}")
        measured[job.testbed] = float(rec["wall_s"])
        log(f"[calibrate] {job.testbed}: {rec['wall_s']:.1f} s per 4,200 s run (sequential, 1 worker)")
    write_calibration(path, measured)
    return measured
