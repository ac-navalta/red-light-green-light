"""M5 statistical analysis: KPI collection, descriptives, Friedman, GW_RTOS paired tests, Pareto, figures.

Reads the finished M5 factorial runs (built exactly as scripts/run_factorial.py builds them) and writes
  results/m5/stats/    m5_kpi_runs.csv, descriptives_*.csv, friedman.csv, kruskal_saturation.csv,
                       gw_vs_comparators.csv, pareto_*.csv
  results/m5/figures/  pareto_*.{png,svg}, cliffs_delta_gw_vs_comparators.{png,svg}
Every number is computed from metrics.json / record.json; nothing is imputed. Flagged runs (collisions
or teleports) are kept (zero survivor bias) and counted in the descriptives.

    .\\.venv\\Scripts\\python.exe scripts\\run_m5_analysis.py
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
for _p in (REPO_ROOT, REPO_ROOT / "scripts"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from run_factorial import DEFAULT_LOCKED_N, factorial_jobs, load_design  # noqa: E402
from run_pilot import DEFAULT_LOCKED_PARAMS  # noqa: E402
from scipy import stats  # noqa: E402

from src.analysis import m5_figures  # noqa: E402
from src.analysis.kpis import collect_kpi_rows  # noqa: E402
from src.analysis.stats_pipeline import (  # noqa: E402
    ANALYSIS_KPIS,
    TREATMENT,
    apply_kpi_exclusions,
    describe,
    describe_strata,
    friedman_table,
    pairwise_table,
    pareto_table,
    strata,
)
from src.batch.cli_support import DEFAULT_RUNS_ROOT  # noqa: E402
from src.batch.runner import read_record  # noqa: E402
from src.controllers import CONTROLLER_NAMES  # noqa: E402

HEADLINE_KPIS = ("ev_duration_s", "ev_waiting_s", "civ_wait_mean_s", "ped_wait_mean_s",
                 "max_starvation_s", "t_settle_paired_s")
PARETO_Y = ("civ_wait_mean_s", "ped_wait_mean_s", "max_starvation_s")


def collect(jobs, root: Path, cache: Path, refresh: bool) -> pd.DataFrame:  # type: ignore[no-untyped-def]
    if cache.exists() and not refresh:
        return pd.read_csv(cache)
    rows = collect_kpi_rows(jobs, root)
    for job in jobs:  # teleports per run, from the run record
        rec = read_record(job, root) or {}
        if rec.get("status") in ("ok", "flagged"):
            rows.append({"testbed": job.testbed, "scenario": job.scenario_tag, "saturation": job.saturation,
                         "ev_profile": job.ev_profile, "ped_regime": job.ped_regime,
                         "controller": job.controller, "config_tag": job.config_tag, "seed": job.seed,
                         "step_length_s": job.step_length_s, "kpi": "teleports",
                         "value": float(rec.get("teleports_total", 0) or 0), "status": rec["status"],
                         "flags": ";".join(rec.get("flags", []))})
    df = pd.DataFrame(rows)
    cache.parent.mkdir(parents=True, exist_ok=True)
    df.to_csv(cache, index=False)
    return df


def kruskal_saturation(df: pd.DataFrame, kpis) -> pd.DataFrame:  # type: ignore[no-untyped-def]
    """Kruskal-Wallis across the independent V/C cells, per testbed x controller x KPI."""
    rows = []
    for (tb, ctrl, kpi), g in df[df["kpi"].isin(list(kpis))].groupby(["testbed", "controller", "kpi"]):
        groups = [s["value"].to_numpy(float) for _, s in g.groupby("saturation")]
        if len(groups) >= 2 and len({v for arr in groups for v in arr}) > 1:
            h, p = stats.kruskal(*groups)
            rows.append({"testbed": tb, "controller": ctrl, "kpi": kpi, "H": float(h), "p": float(p),
                         "n": int(sum(len(a) for a in groups))})
    return pd.DataFrame(rows)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--runs-root", type=Path, default=DEFAULT_RUNS_ROOT)
    p.add_argument("--out-dir", type=Path, default=Path("results") / "m5")
    p.add_argument("--refresh", action="store_true", help="Re-read every run instead of the KPI cache.")
    args = p.parse_args()
    pd.set_option("display.width", 250)
    stats_dir, fig_dir = args.out_dir / "stats", args.out_dir / "figures"
    seeds, beta = load_design(DEFAULT_LOCKED_N, DEFAULT_LOCKED_PARAMS)
    jobs = factorial_jobs(seeds, beta)
    controllers = list(CONTROLLER_NAMES)
    comparators = [c for c in controllers if c != TREATMENT]

    df = collect(jobs, args.runs_root, stats_dir / "m5_kpi_runs.csv", args.refresh)
    df = apply_kpi_exclusions(df[df["kpi"].isin(list(ANALYSIS_KPIS))]).copy()
    print(f"[m5] {len(df)} KPI rows from {df[['testbed', 'scenario', 'controller', 'seed']].drop_duplicates().shape[0]} runs "
          f"(expected {len(jobs)}); seeds {seeds[0]}-{seeds[-1]}; beta* = {beta:g}")
    cov = df.groupby("kpi").size().rename("rows").to_frame()
    cov["expected_runs"] = len(jobs)
    cov.loc["t_settle_paired_s", "expected_runs"] = len(jobs) * 7 // 8  # B1_FT excluded by definition
    cov["note"] = ""
    cov.loc[[k for k in ("ev_tier1_duration_s", "ev_tier2_duration_s") if k in cov.index], "note"] = "runs with >= 1 EV of that tier only"
    cov["non_finite"] = df.groupby("kpi")["value"].apply(lambda s: int((~np.isfinite(s.to_numpy(float))).sum()))
    print("KPI coverage (fewer rows than runs only where the KPI is undefined by construction):")
    print(cov.to_string())

    st_main = strata(df, ("overall", "testbed", "saturation", "testbed_saturation"))
    st_all = strata(df)
    describe(df, ["testbed", "scenario", "controller", "kpi"]).to_csv(stats_dir / "descriptives_by_scenario.csv", index=False)
    desc = describe_strata(df, st_main)
    desc.to_csv(stats_dir / "descriptives_by_stratum.csv", index=False)
    fr = friedman_table(df, ANALYSIS_KPIS, st_all, controllers)
    fr.to_csv(stats_dir / "friedman.csv", index=False)
    kruskal_saturation(df, ANALYSIS_KPIS).to_csv(stats_dir / "kruskal_saturation.csv", index=False)
    pw = pairwise_table(df, ANALYSIS_KPIS, st_all, comparators)
    pw.to_csv(stats_dir / "gw_vs_comparators.csv", index=False)
    for y in PARETO_Y:
        st_p = strata(df, ("testbed_saturation", "scenario"))
        pd.concat([pareto_table(df, "ev_duration_s", y, st_p, controllers, stat=s) for s in ("mean", "median")],
                  ignore_index=True).to_csv(stats_dir / f"pareto_ev_duration_s_vs_{y}.csv", index=False)
        m5_figures.pareto_figure(df, y, controllers, fig_dir)
    m5_figures.effect_size_figure(pw, HEADLINE_KPIS, comparators, fig_dir)

    # ---- headline print
    print("\n== MEDIAN [IQR] per controller, overall (1,080 paired blocks) ==")
    o = desc[desc["stratum"] == "all"].copy()
    o["cell"] = o.apply(lambda r: f"{r['median']:.1f} [{r['q1']:.1f}-{r['q3']:.1f}]", axis=1)
    print(o.pivot(index="controller", columns="kpi", values="cell")[[k for k in HEADLINE_KPIS + ("civ_throughput_vph", "teleports") if k in set(o["kpi"])]]
          .reindex(controllers).to_string())
    print("\n== FRIEDMAN (8 controllers) ==")
    f2 = fr[fr["stratum_level"].isin(["overall", "testbed", "saturation", "testbed_saturation"]) & fr["kpi"].isin(HEADLINE_KPIS)]
    print(f2.assign(cell=f2.apply(lambda r: f"chi2={r['chi2']:.0f} p={r['p']:.1e} W={r['kendall_w']:.2f} n={r['n_blocks']}", axis=1))
          .pivot(index="stratum", columns="kpi", values="cell").to_string())
    sc = fr[(fr["stratum_level"] == "scenario") & fr["kpi"].isin(HEADLINE_KPIS)]
    print("scenarios with Friedman p < 0.05 (of 36):", sc.groupby("kpi")["p"].apply(lambda s: int((s < 0.05).sum())).to_dict())
    for level, names in (("overall", ["all"]), ("testbed", ["testbed_a", "testbed_b"])):
        for name in names:
            s = pw[(pw["stratum_level"] == level) & (pw["stratum"] == name) & pw["kpi"].isin(HEADLINE_KPIS)]
            print(f"\n== GW_RTOS vs comparators [{name}]: % change of mean (+ = GW better for lower-is-better), "
                  "Cliff's delta, Holm-Wilcoxon p ==")
            s = s.assign(cell=s.apply(lambda r: f"{r['pct_change_vs_comparator']:+.1f}% d={r['cliffs_delta']:+.2f} "
                                                f"p={r['p_wilcoxon_holm']:.0e}", axis=1))
            print(s.pivot(index="comparator", columns="kpi", values="cell").reindex(comparators)[list(HEADLINE_KPIS)].to_string())
    sp = pw[(pw["stratum_level"] == "scenario") & pw["kpi"].isin(HEADLINE_KPIS)]
    wins = sp.assign(win=sp["significant_holm"] & sp["gw_better_delta"],
                     loss=sp["significant_holm"] & ~sp["gw_better_delta"])
    print("\n== per-scenario Holm-significant GW wins / losses out of 36 scenarios ==")
    print(wins.groupby(["comparator", "kpi"]).apply(lambda g: f"{int(g['win'].sum())}/{int(g['loss'].sum())}")
          .unstack("kpi").reindex(comparators)[list(HEADLINE_KPIS)].to_string())
    print("\n== Pareto (EV travel time vs y), testbed x V/C strata ==")
    for y in PARETO_Y:
        t_all = pd.read_csv(stats_dir / f"pareto_ev_duration_s_vs_{y}.csv")
        for stat in ("mean", "median"):
            t = t_all[t_all["stat"] == stat]
            ts = t[t["stratum_level"] == "testbed_saturation"]
            sc_t = t[t["stratum_level"] == "scenario"]
            print(f"-- [{stat}] vs {y}: GW on front in {int(ts['gw_on_front'].sum())}/6 strata, {int(sc_t['gw_on_front'].sum())}/36 scenarios; "
              + "; ".join(f"GW dominates {r.split('__')[1]} in {int(sc_t[r].sum())}/36 scenarios"
                          for r in t.columns if r.startswith("gw_dominates__")))
            print(ts[["stratum", "front", "dominates_gw"]].to_string(index=False))
    print(f"\n[m5] stats -> {stats_dir}; figures -> {fig_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
