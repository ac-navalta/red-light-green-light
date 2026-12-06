"""Journal figures for the TRIAGE paper, regenerated from the archived KPI exports (no simulation).

Inputs (read only):
  results/m5/stats/m5_kpi_runs.csv            8 M5 controllers x 1,080 runs
  results/m5/stats/gw_vs_comparators.csv      M5 paired tests (Holm family = the 7 M5 comparators)
  results/r1/<exp>/kpi_runs_long.csv          R1 comparators, when exported (B6_MaxPressure, B7_DelayMP, A3_NoR2)
  results/r1/paper_sensitivity/sensitivity_summary.csv
                                              from `run_sensitivity.py --factors beta tau penetration step
                                              --aggregate-only --output-dir results/r1/paper_sensitivity`
  results/m4/locked_params.json               beta*
  results/m5/audit/m5_pillar3_gw_vs_a2_pairs.csv
                                              which runs raised PRE_FLUSH_IRQ (from the kernel logs)

R1 comparators are tested against GW_RTOS on the same CRN blocks (testbed, scenario, seed) with the
same pairwise_table() as M5, in their own Holm family, so every published M5 row stays bit-identical.
The same holds for the Tier-1 vs Tier-2 contrast (Holm over the R1 controllers only).
Their rows are written to results/r1/paper_stats/{gw_vs_r1_comparators,tier_contrast_r1}.csv.
m5_kpi_runs.csv is the KPI export of results/m4/runs (run_m5_analysis.collect()).

Outputs: PDF (pdf.fonttype 42) to figures/pdf/ and figures/paper/; PNG/SVG companions to figures/png/.

    .venv/bin/python tools/make_paper_figures.py
"""

from __future__ import annotations

import argparse
import json
import shutil
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

import pandas as pd  # noqa: E402

from src.analysis import m5_figures, paper_figures  # noqa: E402
from src.analysis.sensitivity import plot_factor  # noqa: E402
from src.analysis.stats_pipeline import (  # noqa: E402
    ANALYSIS_KPIS,
    TREATMENT,
    apply_kpi_exclusions,
    pairwise_table,
    sla_flags,
    strata,
    tier_contrast,
)

M5_CONTROLLERS = ("GW_RTOS", "A1_NoDebt", "A2_NoSpillback", "B1_FT", "B2_ActEVP", "B3_FullEVP",
                  "B4_Greedy18s", "B5_SDTLP")
# Same as scripts/run_m5_analysis.py
HEADLINE_KPIS = ("ev_duration_s", "ev_waiting_s", "civ_wait_mean_s", "ped_wait_mean_s",
                 "max_starvation_s", "t_settle_paired_s")
PARETO_Y = ("civ_wait_mean_s", "ped_wait_mean_s", "max_starvation_s")
# R1 comparators and where their full (36 scenarios x 30 seeds) export lives
R1_EXPORTS: dict[str, Path] = {
    "B6_MaxPressure": Path("results/r1/b6_mp/kpi_runs_long.csv"),
    "B7_DelayMP": Path("results/r1/b7_dmp/kpi_runs_long.csv"),
    "A3_NoR2": Path("results/r1/a3_nor2/kpi_runs_long.csv"),
}
SENS_FACTORS = ("beta", "tau", "penetration", "step")


def _load_r1(m5: pd.DataFrame) -> tuple[pd.DataFrame, list[str]]:
    """R1 comparator rows restricted to the M5 CRN blocks; only complete exports are used."""
    blocks = m5[m5["controller"] == TREATMENT][["testbed", "scenario", "seed"]].drop_duplicates()
    frames, present = [], []
    for ctrl, path in R1_EXPORTS.items():
        if not path.exists():
            print(f"[fig] {ctrl}: no export at {path}; skipped")
            continue
        d = pd.read_csv(path)
        d = d[d["controller"] == ctrl]
        tags = sorted(d["config_tag"].unique())
        if len(tags) != 1:  # one configuration per controller (B6/B7 'base'; A3_NoR2 'b2' = beta* 2.0)
            print(f"[fig] {ctrl}: config tags {tags} in {path}; ambiguous, skipped")
            continue
        d = d.merge(blocks, on=["testbed", "scenario", "seed"], how="inner")
        n = d[["testbed", "scenario", "seed"]].drop_duplicates().shape[0]
        if n != len(blocks):
            print(f"[fig] {ctrl}: {n}/{len(blocks)} CRN blocks in {path}; incomplete, skipped")
            continue
        frames.append(d)
        present.append(ctrl)
        print(f"[fig] {ctrl}: {n} runs from {path}")
    return (pd.concat(frames, ignore_index=True) if frames else m5.iloc[0:0]), present


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--m5-stats", type=Path, default=Path("results/m5/stats"))
    p.add_argument("--sensitivity-summary", type=Path,
                   default=Path("results/r1/paper_sensitivity/sensitivity_summary.csv"))
    p.add_argument("--locked-params", type=Path, default=Path("results/m4/locked_params.json"))
    p.add_argument("--m5-audit", type=Path, default=Path("results/m5/audit"))
    p.add_argument("--stats-out", type=Path, default=Path("results/r1/paper_stats"))
    p.add_argument("--fig-root", type=Path, default=Path("figures"))
    args = p.parse_args()

    work = args.fig_root / "png"
    m5 = pd.read_csv(args.m5_stats / "m5_kpi_runs.csv")
    m5 = m5[m5["controller"].isin(M5_CONTROLLERS)]
    df = apply_kpi_exclusions(m5[m5["kpi"].isin(list(ANALYSIS_KPIS))])
    made: list[Path] = []

    # Pareto: M5 controllers, one figure per testbed (3 V/C panels)
    for y in PARETO_Y:
        made += m5_figures.pareto_figure(df, y, list(M5_CONTROLLERS), work)

    # Cliff's delta: archived M5 rows verbatim + R1 comparators in their own Holm family
    pw_m5 = pd.read_csv(args.m5_stats / "gw_vs_comparators.csv")
    comparators = [c for c in M5_CONTROLLERS if c != TREATMENT]
    r1, r1_ctrls = _load_r1(m5)
    r1_raw = r1.copy()
    pw = pw_m5
    if r1_ctrls:
        r1 = apply_kpi_exclusions(r1[r1["kpi"].isin(list(ANALYSIS_KPIS))])
        both = pd.concat([df[df["controller"] == TREATMENT], r1], ignore_index=True)
        pw_r1 = pairwise_table(both, ANALYSIS_KPIS, strata(both, ("overall", "testbed", "saturation",
                                                                   "testbed_saturation")), r1_ctrls)
        args.stats_out.mkdir(parents=True, exist_ok=True)
        pw_r1.to_csv(args.stats_out / "gw_vs_r1_comparators.csv", index=False)
        print(f"[fig] R1 paired tests -> {args.stats_out / 'gw_vs_r1_comparators.csv'}")
        pw = pd.concat([pw_m5, pw_r1], ignore_index=True)
        comparators += r1_ctrls
    made += m5_figures.effect_size_figure(pw, HEADLINE_KPIS, comparators, work)

    # Starvation ECDF (one column)
    made += m5_figures.starvation_ecdf_figure(df, work)

    # Controllers listed in the R1 figures: M5 order, A3 next to the other ablations, then B6/B7
    listed = [c for c in ("GW_RTOS", "A1_NoDebt", "A2_NoSpillback", "A3_NoR2", "B1_FT", "B2_ActEVP",
                          "B3_FullEVP", "B4_Greedy18s", "B5_SDTLP", "B6_MaxPressure", "B7_DelayMP")
              if c in M5_CONTROLLERS or c in r1_ctrls]
    raw_all = pd.concat([m5, r1_raw], ignore_index=True)
    all_df = apply_kpi_exclusions(raw_all[raw_all["kpi"].isin(list(ANALYSIS_KPIS))])
    made += paper_figures.kpi_stratified_panel(all_df, listed, work)

    # SLA compliance: definitions of stats_pipeline.sla_flags (as in run_m5_analysis.py)
    flags = sla_flags(raw_all)
    pooled = flags[flags["controller"] == TREATMENT][[c for c, _ in paper_figures.SLA_PANELS]].mean() * 100
    print("[fig] TRIAGE pooled SLA %: " + ", ".join(f"{k} {v:.1f}" for k, v in pooled.items()))
    made += paper_figures.sla_compliance_figure(flags, listed, work)

    # Tier-1 vs Tier-2 (conflict_multiev): archived M5 contrast (Holm over the 8 M5 controllers) + R1 group
    cm = raw_all[raw_all["ev_profile"] == "conflict_multiev"]
    st_tier = strata(cm, ("overall", "testbed"))
    tc = pd.read_csv(args.m5_stats / "tier_contrast.csv")
    if r1_ctrls:
        tc_r1 = tier_contrast(cm, st_tier, r1_ctrls)
        tc_r1.to_csv(args.stats_out / "tier_contrast_r1.csv", index=False)
        tc = pd.concat([tc, tc_r1], ignore_index=True)
    made += paper_figures.tier_wait_figure(cm, tc, listed, work)

    # Pillar 3: the runs where GW_RTOS raised PRE_FLUSH_IRQ (kernel-log audit), diffs from the KPI table
    audit = pd.read_csv(args.m5_audit / "m5_pillar3_gw_vs_a2_pairs.csv")
    fired = audit[audit["gw_pre_flush_ticks"] > 0][["testbed", "scenario", "seed"]]
    kp = m5[m5["controller"].isin([TREATMENT, "A2_NoSpillback"]) & m5["kpi"].isin(["ev_duration_s", "civ_wait_mean_s"])]
    kp = kp.pivot_table(index=["testbed", "scenario", "seed"], columns=["kpi", "controller"], values="value",
                        aggfunc="first")
    diff = pd.DataFrame({k: kp[(k, TREATMENT)] - kp[(k, "A2_NoSpillback")]
                         for k in ("ev_duration_s", "civ_wait_mean_s")}).reset_index()
    pairs = fired.merge(diff, on=["testbed", "scenario", "seed"], how="left")
    print(f"[fig] Pillar 3: {len(pairs)} runs with PRE_FLUSH_IRQ")
    made += paper_figures.pillar3_pairs_figure(pairs, work)

    # Sensitivity (pooled summary from run_sensitivity.py --aggregate-only)
    if args.sensitivity_summary.exists():
        pooled = pd.read_csv(args.sensitivity_summary).to_dict("records")
        beta_star = json.loads(args.locked_params.read_text(encoding="utf-8")).get("beta")
        for f in SENS_FACTORS:
            made += plot_factor(pooled, f, work, beta_selected=float(beta_star) if f == "beta" else None)
    else:
        print(f"[fig] no {args.sensitivity_summary}; sensitivity figures skipped")

    pdfs = [m for m in made if m.suffix == ".pdf"]
    for dest in (args.fig_root / "pdf", args.fig_root / "paper"):
        dest.mkdir(parents=True, exist_ok=True)
        for src in pdfs:
            shutil.copy2(src, dest / src.name)
    for src in pdfs:
        src.unlink()
        print(f"[fig] {src.name} -> {args.fig_root / 'pdf'}, {args.fig_root / 'paper'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
