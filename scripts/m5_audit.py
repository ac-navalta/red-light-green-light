"""M5 integrity, completeness, and Pillar 3 activation audit (reads finished runs; launches no SUMO).

Expected keys: 36 scenarios x 8 controllers x the paired seeds locked in results/m4/pilot/locked_N.json,
built exactly as scripts/run_factorial.py builds them. Writes results/m5/audit/*.csv and prints:
  1. completeness (records, metrics, kernel summaries, logs, KPI finiteness),
  2. integrity per controller x testbed (safety violations, collisions, teleports, EV teleports),
  3. Pillar 3 activation (PRE_FLUSH_IRQ) and paired GW_RTOS vs A2_NoSpillback divergence,
  4. collision concentration and 11-worker CPU-per-step statistics.

    .\\.venv\\Scripts\\python.exe scripts\\m5_audit.py
"""

from __future__ import annotations

import argparse
import sys
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
from functools import partial
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _p in (REPO_ROOT, REPO_ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import pandas as pd  # noqa: E402
from run_factorial import DEFAULT_LOCKED_N, factorial_jobs, load_design  # noqa: E402
from run_pilot import DEFAULT_LOCKED_PARAMS  # noqa: E402

from src.analysis.integrity import integrity_row  # noqa: E402
from src.analysis.kpis import PRIMARY_KPIS, _dig, _load_json  # noqa: E402
from src.batch.cli_support import DEFAULT_RUNS_ROOT  # noqa: E402
from src.batch.runner import RunJob  # noqa: E402

CORE4 = PRIMARY_KPIS


def _core4(job: RunJob, root: Path) -> dict[str, float | None]:
    m = _load_json(job.metrics_path(root)) or {}
    return {k.name: _dig(m, k.path) for k in CORE4}


def gw_vs_a2(jobs: list[RunJob], root: Path, gate: pd.DataFrame) -> pd.DataFrame:
    """Paired (testbed, scenario, seed) comparison of GW_RTOS and A2_NoSpillback on the core-4 KPIs."""
    by_key = {(j.controller, j.testbed, j.scenario_tag, j.seed): j for j in jobs
              if j.controller in ("GW_RTOS", "A2_NoSpillback")}
    rows = []
    for (ctrl, tb, scn, seed), job in sorted(by_key.items()):
        if ctrl != "GW_RTOS":
            continue
        gw, a2 = _core4(job, root), _core4(by_key[("A2_NoSpillback", tb, scn, seed)], root)
        row = {"testbed": tb, "scenario": scn, "saturation": job.saturation, "seed": seed}
        for k in gw:
            row[f"a2_minus_gw__{k}"] = (a2[k] - gw[k]) if gw[k] is not None and a2[k] is not None else None
        row["diverges"] = any(abs(v) > 1e-9 for k, v in row.items() if k.startswith("a2_minus_gw__") and v is not None)
        rows.append(row)
    df = pd.DataFrame(rows)
    fl = gate[gate["controller"] == "GW_RTOS"][["testbed", "scenario", "seed", "pre_flush_ticks"]]
    return df.merge(fl.rename(columns={"pre_flush_ticks": "gw_pre_flush_ticks"}), on=["testbed", "scenario", "seed"])


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--runs-root", type=Path, default=DEFAULT_RUNS_ROOT)
    p.add_argument("--out-dir", type=Path, default=Path("results") / "m5" / "audit")
    p.add_argument("--workers", type=int, default=8)
    args = p.parse_args()
    pd.set_option("display.width", 250)
    seeds, beta = load_design(DEFAULT_LOCKED_N, DEFAULT_LOCKED_PARAMS)
    jobs = factorial_jobs(seeds, beta)
    root = args.runs_root
    out = args.out_dir
    out.mkdir(parents=True, exist_ok=True)

    with ProcessPoolExecutor(max_workers=args.workers) as ex:
        results = list(ex.map(partial(integrity_row, root=root), jobs, chunksize=64))
    runs = pd.DataFrame([r for r, _ in results])
    events = pd.DataFrame([e for _, ev in results for e in ev])
    runs.to_csv(out / "m5_integrity_runs.csv", index=False)
    events.to_csv(out / "m5_collision_events.csv", index=False)

    # ---- 1. completeness
    n_exp = len(jobs)
    n_keys = runs[["controller", "testbed", "scenario", "seed"]].drop_duplicates().shape[0]
    print("== 1. COMPLETENESS ==")
    print(f"expected keys {n_exp} (36 scenarios x 8 controllers x {len(seeds)} seeds {seeds[0]}-{seeds[-1]}, "
          f"beta*={beta:g}); distinct keys audited {n_keys}")
    print("status:", runs["status"].value_counts().to_dict())
    for col in ("record_missing", "metrics_missing", "kernel_summary_missing", "errors_log_missing"):
        print(f"{col}: {int(runs[col].sum())}")
    miss = Counter(k for s in runs["kpis_missing"] for k in filter(None, str(s).split(";")) if s == s)
    print("non-finite / absent KPI values in metrics.json:", dict(miss) or "none")
    if miss:
        mk = runs[runs["kpis_missing"].fillna("") != ""]
        print(mk.groupby(["kpis_missing", "ev_profile"]).size().to_string())

    # ---- 2. integrity
    print("\n== 2. INTEGRITY ==")
    print(f"TOTAL safety_violations = {int(runs['safety_violations'].sum())} over {len(runs)} runs")
    t = runs.groupby(["controller", "testbed"]).agg(
        runs=("seed", "count"), flagged=("status", lambda s: int((s == "flagged").sum())),
        safety_violations=("safety_violations", "sum"), collisions=("collisions", "sum"),
        collision_runs=("collisions", lambda s: int((s > 0).sum())),
        teleports=("teleports", "sum"), ev_teleports=("ev_teleports", "sum"),
        ev_teleport_runs=("ev_teleports", lambda s: int((s > 0).sum())))
    t.to_csv(out / "m5_integrity_by_controller_testbed.csv")
    print(t.to_string())
    reasons: Counter[str] = Counter()
    for s in runs["teleport_reasons"].fillna(""):
        for part in filter(None, str(s).split(";")):
            k, v = part.rsplit("=", 1)
            reasons[k] += int(v)
    print("teleport reasons:", dict(reasons))
    if not events.empty:
        kinds = Counter(("ev" if c.startswith("ev_") else "veh", vk) for c, vk in zip(events["collider"], events["victim_kind"]))
        print(f"collision events in logs: {len(events)}; (collider, victim): {dict(kinds)}")
        jn = events["lane"].str.rsplit("_", n=2).str[0].value_counts()
        print("top junctions:", jn.head(5).to_dict())

    # ---- 3. Pillar 3
    print("\n== 3. PILLAR 3 ACTIVATION ==")
    gate = runs[runs["controller"].isin(["GW_RTOS", "A1_NoDebt", "A2_NoSpillback"])]
    g = gate.groupby(["controller", "testbed", "saturation"]).agg(
        runs=("seed", "count"), runs_with_pre_flush=("pre_flush_ticks", lambda s: int((s > 0).sum())),
        pre_flush_ticks=("pre_flush_ticks", "sum"))
    g.to_csv(out / "m5_pillar3_pre_flush.csv")
    print(g.to_string())
    pairs = gw_vs_a2(jobs, root, gate)
    pairs.to_csv(out / "m5_pillar3_gw_vs_a2_pairs.csv", index=False)
    d = pairs.groupby(["testbed", "saturation"]).agg(
        pairs=("seed", "count"), diverging=("diverges", "sum"),
        gw_pre_flush_runs=("gw_pre_flush_ticks", lambda s: int((s > 0).sum())),
        diverging_without_pre_flush=("diverges", lambda s: int((s & (pairs.loc[s.index, "gw_pre_flush_ticks"] == 0)).sum())))
    d.to_csv(out / "m5_pillar3_divergence_summary.csv")
    print("\n-- GW_RTOS vs A2_NoSpillback, paired (scenario, seed), core-4 KPIs --")
    print(d.to_string())
    dcols = [c for c in pairs.columns if c.startswith("a2_minus_gw__")]
    div = pairs[pairs["diverges"]]
    if not div.empty:
        s = div.groupby("testbed")[dcols].agg(["count", "mean", "median"]).T
        print("A2 - GW_RTOS on diverging pairs (positive = GW_RTOS lower):")
        print(s.to_string(float_format=lambda v: f"{v:,.2f}"))

    # ---- 4. CPU under the 11-worker batch
    print("\n== 4. CPU PER STEP (11-worker batch, kernel summaries) ==")
    c = runs.groupby("controller").agg(
        mean_of_run_means=("mean_cpu_ms", "mean"), max_run_mean=("mean_cpu_ms", "max"),
        median_run_p99=("p99_cpu_ms", "median"), runs_p99_gt_10ms=("p99_cpu_ms", lambda s: int((s > 10).sum())),
        runs_mean_gt_10ms=("mean_cpu_ms", lambda s: int((s > 10).sum())))
    c.to_csv(out / "m5_cpu_11_workers.csv")
    print(c.round(3).to_string())
    print(f"\n[m5-audit] tables -> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
