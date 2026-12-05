"""M4 4-seed paired pilot batch + FHWA Vol. III replication sizing (locks N per scenario).

Matrix: 2 testbeds x 3 V/C x 3 EV profiles x 2 ped regimes = 36 scenarios x 8 controllers
x 4 paired seeds (1001-1004) = 1,152 libsumo runs. GW_RTOS and A2_NoSpillback use the beta
locked by the sensitivity sweep (`results/m4/locked_params.json`); A1_NoDebt forces beta = 0.

Typical use (Linux, repo root; `source .venv/bin/activate` and `export USE_LIBSUMO=1` first):
    python scripts/run_pilot.py --dry-run
    python scripts/run_pilot.py --workers 3 --prune-raw-after-metrics
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from src.analysis.kpis import PRIMARY_KPIS, collect_kpi_rows  # noqa: E402
from src.analysis.replication import (  # noqa: E402
    FIXED_N_RATIONALE,
    N_FLOOR,
    PILOT_SEEDS,
    REL_TOL,
    T_CRIT_PILOT,
    fixed_n_evidence,
    lock_n_per_scenario,
    size_cells,
)
from src.batch.cli_support import (  # noqa: E402
    DEFAULT_CALIBRATION,
    DEFAULT_RUNS_ROOT,
    calibrate_timing,
    dry_run_report,
)
from src.batch.runner import RunJob, default_workers, make_job, run_batch  # noqa: E402
from src.controllers import CONTROLLER_NAMES  # noqa: E402
from src.demand import EVProfile, PedestrianRegime, SaturationRegime  # noqa: E402

TESTBEDS: tuple[str, ...] = ("testbed_a", "testbed_b")
# Controllers that run at the locked beta* (A3_NoR2 is GW_RTOS without R2, so it shares beta*)
BETA_CONTROLLERS: frozenset[str] = frozenset({"GW_RTOS", "A2_NoSpillback", "A3_NoR2"})
DEFAULT_LOCKED_PARAMS = Path("results") / "m4" / "locked_params.json"


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--runs-root", type=Path, default=DEFAULT_RUNS_ROOT)
    p.add_argument("--output-dir", type=Path, default=Path("results") / "m4" / "pilot")
    p.add_argument("--testbeds", nargs="+", default=list(TESTBEDS), choices=TESTBEDS)
    p.add_argument("--seeds", nargs="+", type=int, default=list(PILOT_SEEDS))
    p.add_argument("--workers", type=int, default=default_workers())
    p.add_argument("--beta", type=float, default=None, help="Override the locked beta (GW_RTOS, A2).")
    p.add_argument("--locked-params", type=Path, default=DEFAULT_LOCKED_PARAMS)
    p.add_argument("--prune-raw-after-metrics", action="store_true")
    p.add_argument("--keep-raw-seed", type=int, default=1001)
    p.add_argument("--calibration-file", type=Path, default=DEFAULT_CALIBRATION)
    p.add_argument("--contention", type=float, default=1.5)
    p.add_argument("--lock-fixed-n", type=int, default=None,
                   help="Lock a fixed N paired seeds for every scenario (M4 decision: 30). The FHWA "
                        "per-scenario N stays in locked_N.json as reported, not enforced. An existing "
                        "fixed lock is preserved on re-aggregation unless this flag gives a new N.")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true", help="Enumerate jobs and estimate budget only.")
    mode.add_argument("--calibrate-timing", action="store_true", help="Time 1 sequential run per testbed.")
    mode.add_argument("--aggregate-only", action="store_true", help="Recompute sizing from finished runs.")
    return p.parse_args()


def resolve_beta(args: argparse.Namespace) -> tuple[float | None, str]:
    if args.beta is not None:
        return float(args.beta), "--beta"
    if args.locked_params.exists():
        data = json.loads(args.locked_params.read_text(encoding="utf-8"))
        if "beta" in data:
            return float(data["beta"]), str(args.locked_params)
    return None, "unlocked"


def build_jobs(
    testbeds: list[str],
    seeds: list[int],
    beta: float,
    controllers: tuple[str, ...] | list[str] = CONTROLLER_NAMES,
) -> list[RunJob]:
    """Jobs for testbeds x 18 scenarios x seeds x controllers (default: the 8 M5 controllers)."""
    jobs: list[RunJob] = []
    for tb in testbeds:
        for sat in SaturationRegime:
            for evp in EVProfile:
                for ped in PedestrianRegime:
                    for seed in seeds:
                        for ctrl in controllers:
                            extra = {"beta": beta} if ctrl in BETA_CONTROLLERS else {}
                            jobs.append(make_job(ctrl, tb, sat.value, evp.value, ped.value, seed, **extra))
    return jobs


def aggregate(jobs: list[RunJob], args: argparse.Namespace, beta: float, beta_source: str) -> None:
    import pandas as pd

    out = args.output_dir
    out.mkdir(parents=True, exist_ok=True)
    rows = collect_kpi_rows(jobs, args.runs_root)
    pd.DataFrame(rows).to_csv(out / "pilot_runs.csv", index=False)
    cells = size_cells(rows, step_length_s=1.0, expected_seeds=args.seeds)
    pd.DataFrame([c.__dict__ for c in cells]).to_csv(out / "replication_sizing.csv", index=False)
    locked = lock_n_per_scenario(cells, expected_controllers=CONTROLLER_NAMES)
    n_complete = sum(1 for v in locked.values() if v["complete"])
    fhwa = {
        "generated_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "formula": "N = max(30, ceil((t * s / tol)^2)), tol = max(0.05 * x_bar, abs_floor)",
        "t_crit": T_CRIT_PILOT,
        "rel_tol": REL_TOL,
        "n_floor": N_FLOOR,
        "abs_floor_rule": "EV waiting time only: one simulation step (1.0 s)",
        "pilot_seeds": args.seeds,
        "sizing_kpis": [k.name for k in PRIMARY_KPIS],
        "beta_gw_rtos": beta,
        "beta_source": beta_source,
        "scenarios_complete": n_complete,
        "scenarios_total": len(locked),
        "N_max_over_scenarios": max((v["N"] for v in locked.values() if v["N"] is not None), default=None),
        "scenarios": locked,
    }
    lock_path = out / "locked_N.json"
    prev = json.loads(lock_path.read_text(encoding="utf-8")) if lock_path.exists() else {}
    n_fixed = args.lock_fixed_n
    if n_fixed is None and prev.get("lock_mode") == "fixed_paired_crn":
        n_fixed = int(prev["N"])
    if n_fixed is not None and n_complete != len(locked):
        print(f"ERROR: a fixed N needs a complete pilot ({n_complete}/{len(locked)} scenarios); "
              f"{lock_path} left unchanged.", file=sys.stderr)
        return
    if n_fixed is not None:
        first = min(args.seeds)
        seeds = list(range(first, first + n_fixed))
        if not set(args.seeds) <= set(seeds):
            raise ValueError(f"pilot seeds {args.seeds} must be the first seeds of the fixed-N list")
        same = prev.get("lock_mode") == "fixed_paired_crn" and int(prev.get("N", -1)) == n_fixed
        payload: dict[str, object] = {
            "lock_mode": "fixed_paired_crn",
            "N": n_fixed,
            "seeds": seeds,
            "locked_utc": prev.get("locked_utc") if same else fhwa["generated_utc"],
            "generated_utc": fhwa["generated_utc"],
            "beta_gw_rtos": beta,
            "beta_source": beta_source,
            "scenarios_total": len(locked),
            "controllers": list(CONTROLLER_NAMES),
            "runs_total": n_fixed * len(locked) * len(CONTROLLER_NAMES),
            "runs_reused_from_pilot": len(args.seeds) * len(locked) * len(CONTROLLER_NAMES),
            "deviation": ".claude/rules/stats-verification.md section 1 prescribes N = max(30, N_mm) per "
                         "scenario; the fixed N replaces it by explicit user decision (M4). The FHWA "
                         "per-scenario values are kept below as reported, not enforced.",
            "rationale": list(FIXED_N_RATIONALE),
            "evidence": fixed_n_evidence(cells, rows, n_fixed),
            "fhwa_sizing_reported_not_enforced": fhwa,
        }
    else:
        payload = {"lock_mode": "fhwa_per_scenario", **fhwa}
    lock_path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(f"[pilot] {len(rows)} KPI rows -> {out / 'pilot_runs.csv'}")
    print(f"[pilot] sizing -> {out / 'replication_sizing.csv'}; FHWA N ({n_complete}/{len(locked)} complete) "
          f"and lock -> {lock_path}")
    if n_fixed is not None:
        print(f"[pilot] LOCKED fixed N = {n_fixed} paired seeds {seeds[0]}-{seeds[-1]} for all {len(locked)} "
              f"scenarios ({payload['runs_total']} runs, {payload['runs_reused_from_pilot']} reused from the "
              "pilot). FHWA per-scenario N below is reported, not enforced:")
    for key, v in locked.items():
        print(f"  {key:45s} N={v['N']}  binding={v['binding_controller']}/{v['binding_kpi']} "
              f"(N_mm={v['n_mm_max']}, CV={v['binding_cv']})  flagged_runs={v['n_flagged_runs']}")


def main() -> int:
    args = _parse_args()
    beta, beta_source = resolve_beta(args)
    if beta is None:
        if not (args.dry_run or args.calibrate_timing):
            print("ERROR: beta is not locked yet. Run scripts/run_sensitivity.py first (it writes "
                  f"{args.locked_params}) or pass --beta explicitly.", file=sys.stderr)
            return 2
        beta, beta_source = 1.0, "ASSUMED 1.0 (not yet locked)"
    print(f"[pilot] GW_RTOS / A2_NoSpillback beta = {beta:g} ({beta_source})")

    jobs = build_jobs(args.testbeds, args.seeds, beta)

    if args.dry_run:
        dry_run_report(jobs, args.runs_root, args.workers, "M4 pilot (4-seed FHWA sizing)",
                       args.prune_raw_after_metrics, args.keep_raw_seed, args.calibration_file,
                       args.contention)
        return 0
    if args.calibrate_timing:
        calib_jobs = [make_job("B1_FT", tb, "vc_082", "burst_3ev", "ped_los_e", args.seeds[0])
                      for tb in args.testbeds]
        calibrate_timing(calib_jobs, args.runs_root, args.calibration_file)
        return 0
    if not args.aggregate_only:
        run_batch(jobs, args.runs_root, workers=args.workers,
                  prune_raw_after_metrics=args.prune_raw_after_metrics,
                  keep_raw_seed=args.keep_raw_seed,
                  manifest_path=args.output_dir / "manifest.csv")
    aggregate(jobs, args, beta, beta_source)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
