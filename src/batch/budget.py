"""Wall-clock and disk budget estimation for long M4/M5 batch sweeps (`--dry-run`).

Per-run seconds are taken from the best available evidence, in priority order:
1. **observed**: median `wall_s` of runs already completed by a parallel batch (workers > 1),
   which already includes CPU contention;
2. **calibrated**: sequential `--calibrate-timing` measurement x contention factor;
3. **default**: labelled engineering defaults x contention factor (to be replaced by 1 or 2).
Step length scales per-run time by `1.0 / step_length_s`.
"""

from __future__ import annotations

import json
import statistics
from collections import defaultdict
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path

from src.batch.runner import DONE_STATUSES, RunJob

# Engineering defaults (labelled as such in every report) for 4,200 s runs at step 1.0 s
DEFAULT_SEQUENTIAL_SEC_PER_RUN: dict[str, float] = {"testbed_a": 90.0, "testbed_b": 120.0}
DEFAULT_CONTENTION: float = 1.5
# Disk per run (MB): full raw keeps tripinfo/personinfo/queue/kernel CSV; pruned keeps JSON + stat
RAW_MB_PER_RUN: dict[str, float] = {"testbed_a": 16.5, "testbed_b": 20.0}
PRUNED_MB_PER_RUN: float = 0.25
ROUTE_FILE_MB: dict[str, float] = {"testbed_a": 3.7, "testbed_b": 4.5}


@dataclass(frozen=True)
class TimingModel:
    """Per-(testbed, step) parallel-throughput run time model in seconds."""

    sec_per_run: dict[tuple[str, float], float]
    source: dict[tuple[str, float], str]
    contention: float
    calibration_seq_s: dict[str, float] = field(default_factory=dict)

    def seconds(self, testbed: str, step_length_s: float) -> tuple[float, str]:
        key = (testbed, round(float(step_length_s), 6))
        if key in self.sec_per_run:
            return self.sec_per_run[key], self.source[key]
        base_seq = self.calibration_seq_s.get(testbed)
        src = "calibrated"
        if base_seq is None:
            base_seq = DEFAULT_SEQUENTIAL_SEC_PER_RUN.get(testbed, 120.0)
            src = "default"
        return base_seq * self.contention / max(1e-9, float(step_length_s)), src


def load_timing_model(
    root: Path | str,
    calibration_path: Path | str | None = None,
    contention: float = DEFAULT_CONTENTION,
) -> TimingModel:
    """Build a TimingModel from completed parallel runs and/or a timing calibration file."""
    observed: dict[tuple[str, float], list[float]] = defaultdict(list)
    root_p = Path(root)
    if root_p.exists():
        for rec_path in root_p.rglob("*.record.json"):
            try:
                rec = json.loads(rec_path.read_text(encoding="utf-8"))
            except (OSError, json.JSONDecodeError):
                continue
            if rec.get("status") not in DONE_STATUSES or int(rec.get("workers", 1)) <= 1:
                continue
            key = (str(rec["testbed"]), round(float(rec.get("step_length_s", 1.0)), 6))
            observed[key].append(float(rec["wall_s"]))

    sec: dict[tuple[str, float], float] = {}
    src: dict[tuple[str, float], str] = {}
    for key, vals in observed.items():
        if len(vals) >= 3:
            sec[key] = float(statistics.median(vals))
            src[key] = f"observed(n={len(vals)})"

    calib: dict[str, float] = {}
    if calibration_path is not None and Path(calibration_path).exists():
        data = json.loads(Path(calibration_path).read_text(encoding="utf-8"))
        for tb, entry in data.get("sequential_sec_per_run_step1", {}).items():
            calib[str(tb)] = float(entry)
    return TimingModel(sec_per_run=sec, source=src, contention=float(contention), calibration_seq_s=calib)


@dataclass(frozen=True)
class BudgetEstimate:
    """Dry-run summary of the remaining work for a batch."""

    n_total: int
    n_done: int
    n_pending: int
    n_errors_to_retry: int
    workers: int
    est_cpu_hours: float
    est_wall_hours: float
    est_disk_gb: float
    groups: dict[str, dict[str, float | int | str]]

    def format_report(self, title: str) -> str:
        lines = [
            f"=== {title} : DRY RUN (no SUMO launched) ===",
            f"jobs total={self.n_total}  complete={self.n_done}  pending={self.n_pending} "
            f"(incl. {self.n_errors_to_retry} failed to retry)  workers={self.workers}",
            f"{'group':34s} {'pending':>8s} {'s/run':>8s} {'source':>16s} {'run-hours':>10s}",
        ]
        for name, g in sorted(self.groups.items()):
            lines.append(
                f"{name:34s} {int(g['pending']):8d} {float(g['sec_per_run']):8.0f} "
                f"{str(g['source']):>16s} {float(g['run_hours']):10.2f}"
            )
        lines.append(
            f"ESTIMATED wall-clock ~ {self.est_wall_hours:.2f} h on {self.workers} workers "
            f"(aggregate {self.est_cpu_hours:.1f} run-hours); new disk ~ {self.est_disk_gb:.1f} GB"
        )
        lines.append(
            "NOTE: estimates only; 'default' timings are engineering placeholders until "
            "--calibrate-timing or completed parallel runs provide measured values."
        )
        return "\n".join(lines)


def estimate_budget(
    jobs: Sequence[RunJob],
    statuses: Sequence[str],
    timing: TimingModel,
    workers: int,
    prune_raw_after_metrics: bool = False,
    keep_raw_seed: int | None = 1001,
    missing_route_files: dict[str, int] | None = None,
) -> BudgetEstimate:
    """Estimate wall-clock and disk for the not-yet-completed subset of `jobs`.

    `statuses[i]` is `job_status(jobs[i])`. `sec_per_run` is per-run time under parallel load,
    so throughput is `workers / sec_per_run` and wall = sum(sec) / workers + longest single run.
    """
    if len(jobs) != len(statuses):
        raise ValueError("jobs and statuses must align")
    groups: dict[str, dict[str, float | int | str]] = {}
    total_sec = 0.0
    longest = 0.0
    disk_mb = 0.0
    n_done = n_err = 0
    for job, st in zip(jobs, statuses):
        if st == "done":
            n_done += 1
            continue
        if st == "error":
            n_err += 1
        sec, src = timing.seconds(job.testbed, job.step_length_s)
        total_sec += sec
        longest = max(longest, sec)
        gname = f"{job.testbed} dt={job.step_length_s:g}s"
        g = groups.setdefault(gname, {"pending": 0, "sec_per_run": sec, "source": src, "run_hours": 0.0})
        g["pending"] = int(g["pending"]) + 1
        g["run_hours"] = float(g["run_hours"]) + sec / 3600.0
        keep_full = (not prune_raw_after_metrics) or (
            keep_raw_seed is not None and job.seed == keep_raw_seed
        )
        step_scale = 1.0 / max(1e-9, job.step_length_s)  # kernel CSV/queue rows scale with steps
        disk_mb += (
            RAW_MB_PER_RUN.get(job.testbed, 20.0) * step_scale if keep_full else PRUNED_MB_PER_RUN
        )
    for tb, n in (missing_route_files or {}).items():
        disk_mb += ROUTE_FILE_MB.get(tb, 4.5) * n
    n_pending = len(jobs) - n_done
    wall_s = (total_sec / max(1, workers)) + (longest if n_pending else 0.0)
    return BudgetEstimate(
        n_total=len(jobs),
        n_done=n_done,
        n_pending=n_pending,
        n_errors_to_retry=n_err,
        workers=int(workers),
        est_cpu_hours=total_sec / 3600.0,
        est_wall_hours=wall_s / 3600.0,
        est_disk_gb=disk_mb / 1024.0,
        groups=groups,
    )


def write_calibration(path: Path | str, sequential_sec_by_testbed: dict[str, float]) -> Path:
    """Persist sequential per-run seconds (step 1.0 s) measured by `--calibrate-timing`."""
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(
        json.dumps({"sequential_sec_per_run_step1": sequential_sec_by_testbed}, indent=2) + "\n",
        encoding="utf-8",
    )
    return out
