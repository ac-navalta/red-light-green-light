"""Export per-run KPIs of any run store in the long format of results/m5/stats/m5_kpi_runs.csv.

Reuses `collect()` from scripts/run_m5_analysis.py (and so `src.analysis.kpis.collect_kpi_rows`),
so the columns, KPI names, the per-run `teleports` row, and the status/flags logic are exactly
those of m5_kpi_runs.csv. New controllers are picked up from the runs themselves; new KPIs appear
as soon as they are added to `src.analysis.kpis.ALL_KPIS`.

Job list: by default every completed-or-attempted run found under --runs-root, rebuilt from its
`<run_key>.record.json` (controller, scenario, seed, overrides). Each rebuilt job must reproduce the
recorded run key, otherwise the export stops. The optional --seeds / --scenarios / --controllers
filters narrow that list.

Note: `t_settle_paired_s` is paired against the B1_FT run of the same (testbed, scenario, seed) and
environment overrides (step length, time_to_teleport), looked up in --runs-root first and then in
each --b1-root (read only, e.g. `--b1-root results/m4/runs` for experiments whose runs root holds no
B1_FT runs). It is missing for runs whose B1_FT baseline is in none of them.

Typical use (Linux, repo root):
    source .venv/bin/activate
    python scripts/export_kpi_long.py --runs-root results/r1/<experiment>/runs --out results/r1/<experiment>/kpi_runs_long.csv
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

from run_factorial import parse_seeds  # noqa: E402
from run_m5_analysis import collect  # noqa: E402

from src.batch.runner import RunJob, make_job  # noqa: E402


class JobDiscoveryError(RuntimeError):
    """A record under the runs root cannot be turned back into its RunJob."""


def discover_jobs(root: Path) -> list[RunJob]:
    """Rebuild the RunJob of every `<testbed>/<scenario>/seed<N>/<run_key>.record.json` under `root`."""
    jobs: list[RunJob] = []
    for rec_path in sorted(root.glob("*/*/seed*/*.record.json")):
        try:
            rec = json.loads(rec_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as exc:
            raise JobDiscoveryError(f"unreadable record {rec_path}: {exc}") from exc
        job = make_job(rec["controller"], rec["testbed"], rec["saturation"], rec["ev_profile"],
                       rec["ped_regime"], int(rec["seed"]), **dict(rec.get("overrides") or {}))
        if job.run_key != rec["run_key"] or job.record_path(root) != rec_path:
            raise JobDiscoveryError(
                f"{rec_path}: rebuilt job {job.run_key} at {job.record_path(root)} does not match the record "
                "(non-default horizon/warm-up runs are not supported by discovery)")
        jobs.append(job)
    return jobs


def filter_jobs(
    jobs: list[RunJob],
    seeds: list[int] | None = None,
    scenarios: list[str] | None = None,
    controllers: list[str] | None = None,
) -> list[RunJob]:
    return [
        j for j in jobs
        if (not seeds or j.seed in seeds)
        and (not scenarios or j.scenario_tag in scenarios)
        and (not controllers or j.controller in controllers)
    ]


def export(root: Path, out: Path, jobs: list[RunJob], b1_roots: list[Path] | None = None) -> int:
    """Write the long KPI CSV for `jobs` to `out`; return the number of rows."""
    df = collect(jobs, root, out, refresh=True, b1_roots=tuple(b1_roots or ()))  # writes the CSV
    return len(df)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--runs-root", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--seeds", nargs="+", default=None, metavar="SEED[-SEED]")
    p.add_argument("--scenarios", nargs="+", default=None)
    p.add_argument("--controllers", nargs="+", default=None)
    p.add_argument("--b1-root", action="append", type=Path, default=[],
                   help="Extra read-only runs root to find paired B1_FT baselines in (repeatable).")
    args = p.parse_args()
    if not args.runs_root.is_dir():
        print(f"ERROR: no runs root {args.runs_root}", file=sys.stderr)
        return 2
    try:
        jobs = discover_jobs(args.runs_root)
    except JobDiscoveryError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    seeds = parse_seeds(args.seeds) if args.seeds else None
    jobs = filter_jobs(jobs, seeds, args.scenarios, args.controllers)
    if not jobs:
        print("ERROR: no runs selected", file=sys.stderr)
        return 2
    n_rows = export(args.runs_root, args.out, jobs, args.b1_root)
    print(f"[export] {len(jobs)} runs ({len({j.run_key for j in jobs})} run keys) -> {n_rows} KPI rows -> {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
