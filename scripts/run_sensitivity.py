"""M4 GW_RTOS sensitivity sweeps (RQ4) with a pre-registered beta lock.

Stage 1:  --factors beta                       -> writes results/m4/locked_params.json (beta*)
Stage 2:  --factors tau penetration step       -> runs at the locked beta*

Scope: 8 stress scenarios (both testbeds x {vc_082, vc_105} x {burst_3ev, conflict_multiev} x
ped_los_e) x paired seeds 1001-1010, GW_RTOS only, plus paired B1_FT baselines for T_settle.

Typical use (Linux, repo root; `source .venv/bin/activate` and `export USE_LIBSUMO=1` first):
    python scripts/run_sensitivity.py --factors beta --dry-run
    python scripts/run_sensitivity.py --factors beta --workers 3 --prune-raw-after-metrics
    python scripts/run_sensitivity.py --factors tau penetration step --dry-run
    python scripts/run_sensitivity.py --factors tau penetration step --workers 3 --prune-raw-after-metrics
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

from src.analysis.kpis import collect_kpi_rows  # noqa: E402
from src.analysis.sensitivity import (  # noqa: E402
    FACTORS,
    SENS_SCENARIOS,
    SENS_SEEDS,
    beta_table_from_pooled,
    build_jobs,
    design_points,
    plot_factor,
    select_beta,
    summarize,
)
from src.batch.cli_support import (  # noqa: E402
    DEFAULT_CALIBRATION,
    DEFAULT_RUNS_ROOT,
    add_s3_sync_argument,
    calibrate_timing,
    dry_run_report,
)
from src.batch.runner import default_workers, make_job, run_batch  # noqa: E402

DEFAULT_LOCKED_PARAMS = Path("results") / "m4" / "locked_params.json"


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--factors", nargs="+", default=["beta"], choices=FACTORS)
    p.add_argument("--runs-root", type=Path, default=DEFAULT_RUNS_ROOT)
    p.add_argument("--output-dir", type=Path, default=Path("results") / "m4" / "sensitivity")
    p.add_argument("--locked-params", type=Path, default=DEFAULT_LOCKED_PARAMS)
    p.add_argument("--seeds", nargs="+", type=int, default=list(SENS_SEEDS))
    p.add_argument("--workers", type=int, default=default_workers())
    p.add_argument("--prune-raw-after-metrics", action="store_true")
    p.add_argument("--keep-raw-seed", type=int, default=1001)
    p.add_argument("--calibration-file", type=Path, default=DEFAULT_CALIBRATION)
    p.add_argument("--contention", type=float, default=1.5)
    p.add_argument("--relock", action="store_true",
                   help="Overwrite an existing beta lock (default: verify it and leave lockfiles untouched).")
    p.add_argument("--assume-beta", type=float, default=None,
                   help="Dry-run only: budget stage-2 factors before beta* is locked.")
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--calibrate-timing", action="store_true")
    mode.add_argument("--aggregate-only", action="store_true")
    add_s3_sync_argument(p)
    return p.parse_args()


def _locked_beta(path: Path) -> float | None:
    if path.exists():
        data = json.loads(path.read_text(encoding="utf-8"))
        if "beta" in data:
            return float(data["beta"])
    return None


def aggregate(jobs, tag_map, args: argparse.Namespace, beta_star: float | None) -> None:  # type: ignore[no-untyped-def]
    import pandas as pd

    out = args.output_dir
    out.mkdir(parents=True, exist_ok=True)
    rows = collect_kpi_rows(jobs, args.runs_root)
    pd.DataFrame(rows).to_csv(out / "sensitivity_runs.csv", index=False)
    pooled, per_scn = summarize(rows, tag_map, n_scenarios=len(SENS_SCENARIOS))
    pd.DataFrame(pooled).to_csv(out / "sensitivity_summary.csv", index=False)
    pd.DataFrame(per_scn).to_csv(out / "sensitivity_by_scenario.csv", index=False)
    print(f"[sens] {len(rows)} KPI rows; pooled summary -> {out / 'sensitivity_summary.csv'}")

    if "beta" in args.factors:
        table = beta_table_from_pooled(pooled)
        rule_kpis = {"max_starvation_s", "ev_duration_s", "civ_wait_mean_s"}
        complete = all(
            r["n_seeds"] == len(args.seeds)
            for r in pooled
            if r["factor"] == "beta" and r["kpi"] in rule_kpis
        ) and len(table) == 5
        if not complete:
            print("[sens] beta sweep incomplete (missing seeds/scenarios): beta NOT locked.")
        elif beta_star is not None and not args.relock:
            sel = select_beta(table)
            verdict = "REPRODUCES" if float(sel["beta"]) == float(beta_star) else "DOES NOT REPRODUCE"
            print(f"[sens] pre-registered rule on current runs selects beta = {sel['beta']:g}; "
                  f"{verdict} locked beta* = {beta_star:g}. Lockfiles left untouched (use --relock to overwrite).")
        else:
            sel = select_beta(table)
            sel["generated_utc"] = datetime.now(timezone.utc).isoformat(timespec="seconds")
            sel["seeds"] = args.seeds
            sel["scenarios"] = [f"{tb}/{vc}_{ev}_{ped}" for tb, vc, ev, ped in SENS_SCENARIOS]
            (out / "beta_selection.json").write_text(json.dumps(sel, indent=2) + "\n", encoding="utf-8")
            locked = json.loads(args.locked_params.read_text(encoding="utf-8")) if args.locked_params.exists() else {}
            locked.update({"beta": sel["beta"], "beta_source": str(out / "beta_selection.json"),
                           "locked_utc": sel["generated_utc"]})
            args.locked_params.parent.mkdir(parents=True, exist_ok=True)
            args.locked_params.write_text(json.dumps(locked, indent=2) + "\n", encoding="utf-8")
            beta_star = sel["beta"]
            print(f"[sens] LOCKED beta* = {sel['beta']:g} (feasible {sel['feasible_betas']}) -> {args.locked_params}")

    for factor in args.factors:
        paths = plot_factor(pooled, factor, out / "plots", beta_selected=beta_star if factor == "beta" else None)
        for pth in paths:
            print(f"[sens] plot -> {pth}")


def main() -> int:
    args = _parse_args()
    beta_star = _locked_beta(args.locked_params)
    stage2 = [f for f in args.factors if f != "beta"]
    beta_for_design = beta_star
    if stage2 and beta_star is None:
        if args.dry_run and args.assume_beta is not None:
            beta_for_design = float(args.assume_beta)
            print(f"[sens] beta* not locked yet: budgeting stage-2 with ASSUMED beta = {beta_for_design:g}")
        else:
            print("ERROR: factors tau/penetration/step run at the locked beta*. Run "
                  "`--factors beta` to completion first (or use --dry-run --assume-beta B to budget).",
                  file=sys.stderr)
            return 2
    if beta_for_design is not None:
        print(f"[sens] stage-2 beta* = {beta_for_design:g}")

    points = design_points(args.factors, beta_for_design)
    jobs, tag_map = build_jobs(points, seeds=args.seeds)

    if args.dry_run:
        dry_run_report(jobs, args.runs_root, args.workers,
                       f"M4 sensitivity [{' '.join(args.factors)}]",
                       args.prune_raw_after_metrics, args.keep_raw_seed,
                       args.calibration_file, args.contention)
        return 0
    if args.calibrate_timing:
        calib = [make_job("B1_FT", tb, "vc_082", "burst_3ev", "ped_los_e", args.seeds[0])
                 for tb in ("testbed_a", "testbed_b")]
        calibrate_timing(calib, args.runs_root, args.calibration_file)
        return 0
    if not args.aggregate_only:
        run_batch(jobs, args.runs_root, workers=args.workers,
                  prune_raw_after_metrics=args.prune_raw_after_metrics,
                  keep_raw_seed=args.keep_raw_seed,
                  manifest_path=args.output_dir / f"manifest_{'_'.join(args.factors)}.csv",
                  s3_sync=args.s3_sync)
    aggregate(jobs, tag_map, args, beta_star)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
