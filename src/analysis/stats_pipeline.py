"""M5 statistical pipeline: descriptives, Friedman omnibus, GW_RTOS-vs-comparator paired tests, Pareto.

Input is the long KPI table (one row per run x KPI: testbed, scenario, saturation, ev_profile,
ped_regime, controller, seed, kpi, value). Paired-CRN blocks are (testbed, scenario, seed): every
controller in a block saw the same network, demand routes, and SUMO seed.

Tests (`.claude/rules/stats-verification.md` section 3):
- Descriptives per cell: n, mean, SD, t-based 95% CI, median, IQR, p95, number of flagged runs.
- Friedman omnibus across the 8 controllers on complete blocks, with Kendall's W.
- GW_RTOS vs each comparator on paired blocks: Shapiro-Wilk on the paired differences, two-sided
  Wilcoxon signed-rank (Pratt zero handling) and paired t-test, Holm adjustment over the 7
  comparisons of each (KPI, stratum) family, Cliff's delta, and the percentage change of means.
- Pareto: non-dominated controllers on (EV travel time, X) per stratum, both minimized.

Sign conventions: `diff = comparator - GW_RTOS`; Cliff's delta = P(comparator > GW) - P(comparator < GW).
For a lower-is-better KPI a positive delta or diff therefore favours GW_RTOS; `gw_better` resolves the
direction per KPI.
"""

from __future__ import annotations

import math
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass
from typing import Any

import numpy as np
import pandas as pd
from scipy import stats
from statsmodels.stats.multitest import multipletests

TREATMENT = "GW_RTOS"
BLOCK_COLS: tuple[str, ...] = ("testbed", "scenario", "seed")
ALPHA = 0.05

# KPI name -> (label, unit, better direction)
ANALYSIS_KPIS: dict[str, tuple[str, str, str]] = {
    "ev_duration_s": ("EV travel time", "s", "lower"),
    "ev_waiting_s": ("EV waiting time", "s", "lower"),
    "ev_tier1_duration_s": ("Tier-1 EV travel time", "s", "lower"),
    "ev_tier2_duration_s": ("Tier-2 EV travel time", "s", "lower"),
    "civ_wait_mean_s": ("Civilian mean waiting time", "s", "lower"),
    "civ_wait_p95_s": ("Civilian p95 waiting time", "s", "lower"),
    "ped_wait_mean_s": ("Pedestrian mean waiting time", "s", "lower"),
    "max_starvation_s": ("Max phase starvation", "s", "lower"),
    "t_settle_paired_s": ("Post-preemption settling time", "s", "lower"),
    "civ_throughput_vph": ("Civilian throughput", "veh/h", "higher"),
    "teleports": ("SUMO teleports", "count", "lower"),
    "co2_kg": ("CO2", "kg", "lower"),
}


# Controllers for which a KPI is undefined by construction. T_settle is measured against the paired
# B1_FT cross-street baseline and B1_FT never preempts, so its own T_settle is identically 0.
KPI_EXCLUDED_CONTROLLERS: dict[str, tuple[str, ...]] = {"t_settle_paired_s": ("B1_FT",)}


def apply_kpi_exclusions(df: pd.DataFrame) -> pd.DataFrame:
    drop = pd.Series(False, index=df.index)
    for kpi, ctrls in KPI_EXCLUDED_CONTROLLERS.items():
        drop |= (df["kpi"] == kpi) & df["controller"].isin(ctrls)
    return df[~drop]


@dataclass(frozen=True)
class Stratum:
    """A named subset of runs (e.g. testbed_b x vc_105) used for one family of tests."""

    level: str
    name: str
    mask: Callable[[pd.DataFrame], pd.Series]


def strata(df: pd.DataFrame, levels: Sequence[str] = ("overall", "testbed", "saturation",
                                                     "testbed_saturation", "scenario")) -> list[Stratum]:
    out: list[Stratum] = []
    if "overall" in levels:
        out.append(Stratum("overall", "all", lambda d: pd.Series(True, index=d.index)))
    if "testbed" in levels:
        for tb in sorted(df["testbed"].unique()):
            out.append(Stratum("testbed", tb, lambda d, tb=tb: d["testbed"] == tb))
    if "saturation" in levels:
        for vc in sorted(df["saturation"].unique()):
            out.append(Stratum("saturation", vc, lambda d, vc=vc: d["saturation"] == vc))
    if "testbed_saturation" in levels:
        for tb in sorted(df["testbed"].unique()):
            for vc in sorted(df["saturation"].unique()):
                out.append(Stratum("testbed_saturation", f"{tb}/{vc}",
                                   lambda d, tb=tb, vc=vc: (d["testbed"] == tb) & (d["saturation"] == vc)))
    if "scenario" in levels:
        for tb, scn in sorted(df[["testbed", "scenario"]].drop_duplicates().itertuples(index=False)):
            out.append(Stratum("scenario", f"{tb}/{scn}",
                               lambda d, tb=tb, scn=scn: (d["testbed"] == tb) & (d["scenario"] == scn)))
    return out


# ------------------------------------------------------------------------------------------
# Effect sizes and descriptives
# ------------------------------------------------------------------------------------------

def cliffs_delta(x: Sequence[float] | np.ndarray, y: Sequence[float] | np.ndarray) -> float:
    """Cliff's delta = P(X > Y) - P(X < Y) over all cross pairs (distribution-free, in [-1, 1])."""
    a = np.asarray(x, dtype=float)
    b = np.asarray(y, dtype=float)
    if a.size == 0 or b.size == 0:
        return math.nan
    b_sorted = np.sort(b)
    less = np.searchsorted(b_sorted, a, side="left")          # count of y < x_i
    leq = np.searchsorted(b_sorted, a, side="right")          # count of y <= x_i
    gt = less.sum()                                            # pairs with x > y
    lt = (b.size - leq).sum()                                  # pairs with x < y
    return float((gt - lt) / (a.size * b.size))


def cliffs_magnitude(delta: float) -> str:
    """Romano et al. (2006) thresholds: 0.147 / 0.33 / 0.474."""
    if not math.isfinite(delta):
        return "n/a"
    d = abs(delta)
    return "negligible" if d < 0.147 else "small" if d < 0.33 else "medium" if d < 0.474 else "large"


def _ci95_half(v: np.ndarray) -> float:
    if v.size < 2:
        return math.nan
    return float(stats.t.ppf(0.975, v.size - 1) * np.std(v, ddof=1) / math.sqrt(v.size))


def describe(df: pd.DataFrame, group_cols: Sequence[str]) -> pd.DataFrame:
    """n, mean, SD, 95% CI half-width, median, Q1, Q3, IQR, p95, min, max, flagged runs per group."""
    rows = []
    for key, g in df.groupby(list(group_cols), sort=True):
        v = g["value"].to_numpy(dtype=float)
        q1, med, q3, p95 = np.percentile(v, [25, 50, 75, 95])
        rows.append({**dict(zip(group_cols, key if isinstance(key, tuple) else (key,))),
                     "n": int(v.size), "mean": float(v.mean()),
                     "sd": float(np.std(v, ddof=1)) if v.size > 1 else math.nan,
                     "ci95_half": _ci95_half(v), "median": float(med), "q1": float(q1), "q3": float(q3),
                     "iqr": float(q3 - q1), "p95": float(p95), "min": float(v.min()), "max": float(v.max()),
                     "n_flagged": int((g["status"] == "flagged").sum()) if "status" in g else 0})
    return pd.DataFrame(rows)


def describe_strata(df: pd.DataFrame, strata_list: Iterable[Stratum]) -> pd.DataFrame:
    parts = []
    for st in strata_list:
        sub = df[st.mask(df)]
        if sub.empty:
            continue
        d = describe(sub, ["kpi", "controller"])
        d.insert(0, "stratum", st.name)
        d.insert(0, "stratum_level", st.level)
        parts.append(d)
    return pd.concat(parts, ignore_index=True) if parts else pd.DataFrame()


# ------------------------------------------------------------------------------------------
# Omnibus and pairwise tests
# ------------------------------------------------------------------------------------------

def block_matrix(df: pd.DataFrame, kpi: str, controllers: Sequence[str]) -> pd.DataFrame:
    """Blocks x controllers for one KPI, complete blocks only (paired CRN)."""
    sub = df[df["kpi"] == kpi]
    wide = sub.pivot_table(index=list(BLOCK_COLS), columns="controller", values="value", aggfunc="first")
    cols = [c for c in controllers if c in wide.columns]
    return wide[cols].dropna()


def friedman(df: pd.DataFrame, kpi: str, controllers: Sequence[str]) -> dict[str, Any]:
    """Friedman chi-square across controllers on complete blocks, Kendall's W, and mean ranks."""
    m = block_matrix(df, kpi, controllers)
    n, k = m.shape
    out: dict[str, Any] = {"kpi": kpi, "n_blocks": int(n), "k": int(k)}
    if n < 2 or k < 3 or np.allclose(m.to_numpy(), m.to_numpy()[:, :1]):
        out.update({"chi2": math.nan, "p": math.nan, "kendall_w": math.nan})
        return out
    chi2, p = stats.friedmanchisquare(*[m[c].to_numpy(dtype=float) for c in m.columns])
    ranks = m.rank(axis=1, method="average").mean()
    out.update({"chi2": float(chi2), "p": float(p), "kendall_w": float(chi2 / (n * (k - 1)))})
    out.update({f"mean_rank__{c}": float(ranks[c]) for c in m.columns})
    return out


def friedman_table(df: pd.DataFrame, kpis: Iterable[str], strata_list: Iterable[Stratum],
                   controllers: Sequence[str]) -> pd.DataFrame:
    rows = []
    for st in strata_list:
        sub = df[st.mask(df)]
        for kpi in kpis:
            if (sub["kpi"] == kpi).any():
                rows.append({"stratum_level": st.level, "stratum": st.name, **friedman(sub, kpi, controllers)})
    return pd.DataFrame(rows)


def paired_vs_treatment(df: pd.DataFrame, kpi: str, comparators: Sequence[str],
                        treatment: str = TREATMENT) -> list[dict[str, Any]]:
    """One row per comparator: paired diffs (comparator - treatment) on complete blocks."""
    m = block_matrix(df, kpi, [treatment, *comparators])
    direction = ANALYSIS_KPIS.get(kpi, ("", "", "lower"))[2]
    rows = []
    for comp in comparators:
        if comp not in m.columns or treatment not in m.columns:
            continue
        pair = m[[comp, treatment]].dropna()
        c, t = pair[comp].to_numpy(dtype=float), pair[treatment].to_numpy(dtype=float)
        d = c - t
        n, nz = int(d.size), int(np.count_nonzero(np.abs(d) > 1e-12))
        row: dict[str, Any] = {"kpi": kpi, "comparator": comp, "n_pairs": n, "n_nonzero_diff": nz,
                               "mean_gw": float(t.mean()) if n else math.nan,
                               "mean_comparator": float(c.mean()) if n else math.nan,
                               "median_gw": float(np.median(t)) if n else math.nan,
                               "median_comparator": float(np.median(c)) if n else math.nan,
                               "mean_diff": float(d.mean()) if n else math.nan,
                               "median_diff": float(np.median(d)) if n else math.nan}
        row["pct_change_vs_comparator"] = (
            100.0 * (row["mean_comparator"] - row["mean_gw"]) / abs(row["mean_comparator"])
            if n and row["mean_comparator"] not in (0.0,) else math.nan)
        if nz == 0:
            row.update({"wilcoxon_stat": math.nan, "p_wilcoxon": 1.0, "p_ttest": 1.0,
                        "shapiro_p": math.nan})
        else:
            w = stats.wilcoxon(c, t, zero_method="pratt", alternative="two-sided")
            row.update({"wilcoxon_stat": float(w.statistic), "p_wilcoxon": float(w.pvalue),
                        # Constant non-zero differences: the t statistic is undefined (zero variance)
                        "p_ttest": float(stats.ttest_rel(c, t).pvalue) if np.std(d) > 0 else math.nan,
                        "shapiro_p": float(stats.shapiro(d).pvalue) if n >= 3 and np.ptp(d) > 0 else math.nan})
        delta = cliffs_delta(c, t)
        row.update({"cliffs_delta": delta, "cliffs_magnitude": cliffs_magnitude(delta),
                    "better_direction": direction})
        sign = row["mean_diff"] if direction == "lower" else -row["mean_diff"]
        row["gw_better_mean"] = bool(sign > 0) if n else False
        dsign = delta if direction == "lower" else -delta
        row["gw_better_delta"] = bool(dsign > 0) if math.isfinite(delta) else False
        rows.append(row)
    return rows


def holm(pvals: Sequence[float]) -> list[float]:
    p = np.asarray(pvals, dtype=float)
    ok = np.isfinite(p)
    adj = np.full(p.shape, math.nan)
    if ok.any():
        adj[ok] = multipletests(p[ok], alpha=ALPHA, method="holm")[1]
    return adj.tolist()


def pairwise_table(df: pd.DataFrame, kpis: Iterable[str], strata_list: Iterable[Stratum],
                   comparators: Sequence[str], treatment: str = TREATMENT) -> pd.DataFrame:
    """GW_RTOS vs each comparator, Holm-adjusted within every (KPI, stratum) family of comparisons."""
    out = []
    for st in strata_list:
        sub = df[st.mask(df)]
        for kpi in kpis:
            rows = paired_vs_treatment(sub, kpi, comparators, treatment)
            if not rows:
                continue
            for r, padj in zip(rows, holm([r["p_wilcoxon"] for r in rows])):
                r["p_wilcoxon_holm"] = padj
            for r, padj in zip(rows, holm([r["p_ttest"] for r in rows])):
                r["p_ttest_holm"] = padj
            for r in rows:
                r["normal_diffs"] = bool(math.isfinite(r["shapiro_p"]) and r["shapiro_p"] >= ALPHA)
                r["significant_holm"] = bool(r["p_wilcoxon_holm"] < ALPHA)
                out.append({"stratum_level": st.level, "stratum": st.name, **r})
    return pd.DataFrame(out)


# ------------------------------------------------------------------------------------------
# Pareto
# ------------------------------------------------------------------------------------------

def dominates(a: Sequence[float], b: Sequence[float]) -> bool:
    """a Pareto-dominates b when no worse on every (minimized) objective and better on one."""
    return all(x <= y for x, y in zip(a, b)) and any(x < y for x, y in zip(a, b))


def pareto_front(points: Mapping[str, Sequence[float]]) -> set[str]:
    return {k for k, p in points.items() if not any(dominates(q, p) for j, q in points.items() if j != k)}


def pareto_table(df: pd.DataFrame, x_kpi: str, y_kpi: str, strata_list: Iterable[Stratum],
                 controllers: Sequence[str], treatment: str = TREATMENT,
                 rivals: Sequence[str] = ("B3_FullEVP", "B4_Greedy18s", "B5_SDTLP"),
                 stat: str = "mean") -> pd.DataFrame:
    """Per stratum: controller `stat` (mean or median) on (x, y), front membership, GW-vs-rival dominance."""
    rows = []
    for st in strata_list:
        sub = df[st.mask(df) & df["kpi"].isin([x_kpi, y_kpi])]
        means = sub.groupby(["controller", "kpi"])["value"].agg(stat).unstack("kpi")
        if x_kpi not in means or y_kpi not in means:
            continue
        pts = {c: (float(means.loc[c, x_kpi]), float(means.loc[c, y_kpi])) for c in controllers if c in means.index}
        front = pareto_front(pts)
        row: dict[str, Any] = {"stratum_level": st.level, "stratum": st.name, "stat": stat,
                               "x_kpi": x_kpi, "y_kpi": y_kpi,
                               "front": ";".join(c for c in controllers if c in front),
                               "gw_on_front": treatment in front,
                               "dominates_gw": ";".join(c for c in controllers
                                                        if c in pts and dominates(pts[c], pts[treatment]))}
        for r in rivals:
            if r in pts:
                row[f"gw_dominates__{r}"] = dominates(pts[treatment], pts[r])
        for c, (x, y) in pts.items():
            row[f"x__{c}"], row[f"y__{c}"] = x, y
        rows.append(row)
    return pd.DataFrame(rows)
