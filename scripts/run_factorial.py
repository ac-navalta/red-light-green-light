"""M5 full factorial batch: execution only (KPI aggregation and inferential tests are M5 analysis).

Matrix: 2 testbeds x 3 V/C x 3 EV profiles x 2 ped regimes = 36 scenarios x 8 controllers x the
N paired CRN seeds locked in `results/m4/pilot/locked_N.json` (fixed N = 30: seeds 1001-1030).
Jobs are built by the same function as the M4 pilot (`run_pilot.build_jobs`) with the beta* from
`results/m4/locked_params.json`, so the 4 pilot seeds (1001-1004) share run keys with the pilot and
are reused, not re-run. Runs live in the shared run store (`results/m4/runs`), which is where that
reuse happens.

The runner refuses to start unless locked_N.json holds a fixed lock and its beta matches
locked_params.json, so M5 cannot silently run against a stale design.

The batch is resumable: a run whose record and metrics.json are already complete is skipped,
so re-running the same command after an interruption only executes the missing runs.

Typical use (Linux, repo root):
    source .venv/bin/activate
    export USE_LIBSUMO=1
    python scripts/run_factorial.py --dry-run --workers 3 --prune-raw-after-metrics
    python scripts/run_factorial.py --workers 3 --prune-raw-after-metrics
    python scripts/run_factorial.py --workers 3 --prune-raw-after-metrics --s3-sync s3://<bucket>/<prefix>
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _p in (REPO_ROOT, REPO_ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from run_pilot import DEFAULT_LOCKED_PARAMS, TESTBEDS, build_jobs  # noqa: E402

from src.batch.cli_support import (  # noqa: E402
    DEFAULT_CALIBRATION,
    DEFAULT_RUNS_ROOT,
    add_s3_sync_argument,
    dry_run_report,
)
from src.batch.runner import RunJob, default_workers, run_batch  # noqa: E402

DEFAULT_LOCKED_N = Path("results") / "m4" / "pilot" / "locked_N.json"


class DesignLockError(RuntimeError):
    """The M4 design lockfiles are missing or inconsistent."""


def load_design(locked_n_path: Path, locked_params_path: Path) -> tuple[list[int], float]:
    """Return (paired seeds, beta*) from the M4 lockfiles, refusing anything but a consistent fixed lock."""
    if not locked_n_path.exists() or not locked_params_path.exists():
        raise DesignLockError(f"missing lockfile: {locked_n_path} / {locked_params_path}")
    lock = json.loads(locked_n_path.read_text(encoding="utf-8"))
    params = json.loads(locked_params_path.read_text(encoding="utf-8"))
    if lock.get("lock_mode") != "fixed_paired_crn":
        raise DesignLockError(f"{locked_n_path} is not a fixed paired-CRN lock (lock_mode={lock.get('lock_mode')!r})")
    seeds = [int(s) for s in lock["seeds"]]
    if len(seeds) != int(lock["N"]) or len(set(seeds)) != len(seeds):
        raise DesignLockError(f"{locked_n_path}: seeds do not match N = {lock['N']}")
    beta = float(params["beta"])
    if float(lock["beta_gw_rtos"]) != beta:
        raise DesignLockError(f"beta mismatch: locked_N.json used {lock['beta_gw_rtos']}, "
                              f"locked_params.json has {beta}; re-run the pilot aggregate first")
    return seeds, beta


def factorial_jobs(seeds: list[int], beta: float, testbeds: list[str] | None = None) -> list[RunJob]:
    return build_jobs(list(testbeds or TESTBEDS), seeds, beta)


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--runs-root", type=Path, default=DEFAULT_RUNS_ROOT)
    p.add_argument("--output-dir", type=Path, default=Path("results") / "m5")
    p.add_argument("--locked-n", type=Path, default=DEFAULT_LOCKED_N)
    p.add_argument("--locked-params", type=Path, default=DEFAULT_LOCKED_PARAMS)
    p.add_argument("--testbeds", nargs="+", default=list(TESTBEDS), choices=TESTBEDS)
    p.add_argument("--workers", type=int, default=default_workers())
    p.add_argument("--prune-raw-after-metrics", action="store_true")
    p.add_argument("--keep-raw-seed", type=int, default=1001)
    p.add_argument("--calibration-file", type=Path, default=DEFAULT_CALIBRATION)
    p.add_argument("--contention", type=float, default=1.5)
    p.add_argument("--dry-run", action="store_true", help="Enumerate jobs and estimate budget only.")
    add_s3_sync_argument(p)
    return p.parse_args()


def main() -> int:
    args = _parse_args()
    try:
        seeds, beta = load_design(args.locked_n, args.locked_params)
    except DesignLockError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    jobs = factorial_jobs(seeds, beta, args.testbeds)
    print(f"[m5] {len(jobs)} jobs: {len(args.testbeds)} testbeds x 18 scenarios x 8 controllers x "
          f"N = {len(seeds)} seeds ({seeds[0]}-{seeds[-1]}); GW_RTOS / A2_NoSpillback beta* = {beta:g}")
    if args.dry_run:
        dry_run_report(jobs, args.runs_root, args.workers, "M5 full factorial",
                       args.prune_raw_after_metrics, args.keep_raw_seed, args.calibration_file,
                       args.contention)
        return 0
    args.output_dir.mkdir(parents=True, exist_ok=True)
    run_batch(jobs, args.runs_root, workers=args.workers,
              prune_raw_after_metrics=args.prune_raw_after_metrics,
              keep_raw_seed=args.keep_raw_seed,
              manifest_path=args.output_dir / "manifest.csv",
              s3_sync=args.s3_sync)
    print(f"[m5] batch finished; manifest -> {args.output_dir / 'manifest.csv'}. "
          "KPI aggregation and statistics are the M5 analysis step.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
