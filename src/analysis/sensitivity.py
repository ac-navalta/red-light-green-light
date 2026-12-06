"""M4 GW_RTOS one-factor-at-a-time sensitivity design, summaries, beta selection, and plots.

Stage 1 (`beta`): beta in {0.25, 0.5, 1, 2, 4}; the pre-registered rule then locks beta*.
Stage 2 (at beta*):
- `tau`: tau_V2X in {0, 100, 250, 500} ms, compensated (Delta_comm = tau*EVS) vs uncompensated
  (Delta_comm = 0) at dt = 1.0 s, plus tau in {0, 500} ms at dt = 0.5 s (500 ms = a real 1-tick
  FIFO delay).
- `penetration`: p in {25, 50, 75, 100}% for `fusion` (80 m near-stopbar loop + upstream CVs) and
  `v2x_only` (CVs only), against the 250 m E2-only reference.
- `step`: dt in {1.0, 0.5} s.
B1_FT runs (dt 1.0 and 0.5) supply the paired non-EVP baseline for T_settle.

Pooled statistics are paired by seed: for each seed the KPI is averaged over all scenarios
(equal weight), then mean / SD / t-based 95% CI are taken across seeds.
"""

from __future__ import annotations

import math
from collections import defaultdict
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from scipy import stats

from src.batch.runner import RunJob, make_job

SENS_SEEDS: tuple[int, ...] = tuple(range(1001, 1011))
SENS_SCENARIOS: tuple[tuple[str, str, str, str], ...] = tuple(
    (tb, vc, ev, "ped_los_e")
    for tb in ("testbed_a", "testbed_b")
    for vc in ("vc_082", "vc_105")
    for ev in ("burst_3ev", "conflict_multiev")
)
BETA_LEVELS: tuple[float, ...] = (0.25, 0.5, 1.0, 2.0, 4.0)
BETA_ADMISSIBLE: tuple[float, ...] = (0.5, 1.0, 2.0)
TAU_MS_LEVELS: tuple[int, ...] = (0, 100, 250, 500)
TAU_MS_LEVELS_HALF_STEP: tuple[int, ...] = (0, 500)
PENETRATION_LEVELS: tuple[float, ...] = (0.25, 0.5, 0.75, 1.0)
SENSING_MODES: tuple[str, ...] = ("fusion", "v2x_only")
STEP_LEVELS: tuple[float, ...] = (1.0, 0.5)
FACTORS: tuple[str, ...] = ("beta", "tau", "penetration", "step")
EV_TIME_GUARD: float = 1.05
PLOT_KPIS: tuple[str, ...] = (
    "ev_duration_s",
    "ev_waiting_s",
    "civ_wait_mean_s",
    "ped_wait_mean_s",
    "max_starvation_s",
    "t_settle_paired_s",
)


@dataclass(frozen=True)
class SweepPoint:
    """One plotted level of one factor/variant, mapped to a GW_RTOS run configuration."""

    factor: str
    variant: str
    level: float
    overrides: tuple[tuple[str, Any], ...]

    @property
    def override_map(self) -> dict[str, Any]:
        return dict(self.overrides)


def design_points(factors: Sequence[str], beta_locked: float | None) -> list[SweepPoint]:
    """Enumerate sweep points; stage-2 factors require the locked beta*."""
    pts: list[SweepPoint] = []
    for factor in factors:
        if factor == "beta":
            pts += [SweepPoint("beta", "GW_RTOS", b, (("beta", b),)) for b in BETA_LEVELS]
            continue
        if beta_locked is None:
            raise ValueError(f"Factor '{factor}' runs at the locked beta*; run --factors beta first.")
        b = float(beta_locked)
        if factor == "tau":
            for dt, levels in ((1.0, TAU_MS_LEVELS), (0.5, TAU_MS_LEVELS_HALF_STEP)):
                for comp in (True, False):
                    label = f"{'compensated' if comp else 'uncompensated'}, dt={dt:g} s"
                    for ms in levels:
                        ov: dict[str, Any] = {"beta": b, "step_length_s": dt, "tau_v2x_s": ms / 1000.0}
                        if ms > 0:
                            ov["latency_compensation"] = comp
                        pts.append(SweepPoint("tau", label, float(ms), tuple(sorted(ov.items()))))
        elif factor == "penetration":
            pts.append(SweepPoint("penetration", "e2_250m (reference)", math.nan, (("beta", b),)))
            for mode in SENSING_MODES:
                for p in PENETRATION_LEVELS:
                    ov = {"beta": b, "queue_sensing": mode, "v2x_penetration": p}
                    pts.append(SweepPoint("penetration", mode, p * 100.0, tuple(sorted(ov.items()))))
        elif factor == "step":
            pts += [
                SweepPoint("step", "GW_RTOS", dt, tuple(sorted({"beta": b, "step_length_s": dt}.items())))
                for dt in STEP_LEVELS
            ]
        else:
            raise ValueError(f"Unknown factor {factor!r}; valid: {FACTORS}")
    return pts


def _job_for(point_overrides: Mapping[str, Any], controller: str, scn: tuple[str, str, str, str], seed: int) -> RunJob:
    return make_job(controller, *scn, seed, **point_overrides)


def build_jobs(
    points: Sequence[SweepPoint],
    scenarios: Sequence[tuple[str, str, str, str]] = SENS_SCENARIOS,
    seeds: Sequence[int] = SENS_SEEDS,
) -> tuple[list[RunJob], dict[str, list[SweepPoint]]]:
    """GW_RTOS jobs for every point + paired B1_FT baselines; also config_tag -> points map."""
    jobs: set[RunJob] = set()
    tag_to_points: dict[str, list[SweepPoint]] = defaultdict(list)
    steps = {float(p.override_map.get("step_length_s", 1.0)) for p in points}
    for scn in scenarios:
        for seed in seeds:
            for p in points:
                j = _job_for(p.override_map, "GW_RTOS", scn, seed)
                jobs.add(j)
                if p not in tag_to_points[j.config_tag]:
                    tag_to_points[j.config_tag].append(p)
            for dt in steps:
                jobs.add(make_job("B1_FT", *scn, seed, step_length_s=dt))
    return sorted(jobs), dict(tag_to_points)


def _t_ci(vals: np.ndarray) -> float:
    n = vals.size
    if n < 2:
        return math.nan
    return float(stats.t.ppf(0.975, n - 1) * np.std(vals, ddof=1) / math.sqrt(n))


def summarize(
    rows: Iterable[Mapping[str, Any]],
    tag_to_points: Mapping[str, Sequence[SweepPoint]],
    n_scenarios: int = len(SENS_SCENARIOS),
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """Return (pooled-by-seed summary, per-scenario summary) for GW_RTOS sweep rows."""
    by_cell_seed: dict[tuple[str, str, float, str, int], dict[str, float]] = defaultdict(dict)
    by_cell_scn: dict[tuple[str, str, float, str, str], list[float]] = defaultdict(list)
    for r in rows:
        if r["controller"] != "GW_RTOS":
            continue
        for p in tag_to_points.get(r["config_tag"], ()):
            key = (p.factor, p.variant, p.level, r["kpi"])
            by_cell_seed[key + (int(r["seed"]),)][f"{r['testbed']}/{r['scenario']}"] = float(r["value"])
            by_cell_scn[key + (f"{r['testbed']}/{r['scenario']}",)].append(float(r["value"]))

    pooled_acc: dict[tuple[str, str, float, str], list[float]] = defaultdict(list)
    dropped: dict[tuple[str, str, float, str], int] = defaultdict(int)
    for (factor, variant, level, kpi, _seed), per_scn in by_cell_seed.items():
        if len(per_scn) == n_scenarios:
            pooled_acc[(factor, variant, level, kpi)].append(float(np.mean(list(per_scn.values()))))
        else:
            dropped[(factor, variant, level, kpi)] += 1

    pooled: list[dict[str, Any]] = []
    for (factor, variant, level, kpi), vals_l in sorted(pooled_acc.items(), key=lambda kv: (kv[0][0], kv[0][1], -1e18 if math.isnan(kv[0][2]) else kv[0][2], kv[0][3])):
        vals = np.asarray(vals_l, dtype=np.float64)
        pooled.append({
            "factor": factor, "variant": variant, "level": level, "kpi": kpi,
            "n_seeds": int(vals.size), "mean": float(np.mean(vals)),
            "sd": float(np.std(vals, ddof=1)) if vals.size > 1 else math.nan,
            "ci95_half": _t_ci(vals), "seeds_dropped_incomplete": dropped.get((factor, variant, level, kpi), 0),
        })
    per_scn: list[dict[str, Any]] = []
    for (factor, variant, level, kpi, scn), vals_l in sorted(by_cell_scn.items(), key=lambda kv: str(kv[0])):
        vals = np.asarray(vals_l, dtype=np.float64)
        per_scn.append({
            "factor": factor, "variant": variant, "level": level, "kpi": kpi, "scenario": scn,
            "n_seeds": int(vals.size), "mean": float(np.mean(vals)),
            "sd": float(np.std(vals, ddof=1)) if vals.size > 1 else math.nan, "ci95_half": _t_ci(vals),
        })
    return pooled, per_scn


def select_beta(
    table: Mapping[float, Mapping[str, float]],
    admissible: Sequence[float] = BETA_ADMISSIBLE,
    ev_guard: float = EV_TIME_GUARD,
) -> dict[str, Any]:
    """Pre-registered rule: argmin mean max-phase-starvation over admissible beta, subject to
    EV travel time <= ev_guard x best admissible EV time; tie-break lower civilian mean wait,
    then lower beta. `table[beta]` holds equal-weighted scenario means for the three KPIs."""
    cands = [float(b) for b in admissible if float(b) in table]
    missing = [float(b) for b in admissible if float(b) not in table]
    if missing:
        raise ValueError(f"Cannot select beta: no results for admissible beta {missing}")
    best_ev = min(table[b]["ev_duration_s"] for b in cands)
    feasible = [b for b in cands if table[b]["ev_duration_s"] <= ev_guard * best_ev + 1e-12]
    chosen = min(
        feasible,
        key=lambda b: (round(table[b]["max_starvation_s"], 9), round(table[b]["civ_wait_mean_s"], 9), b),
    )
    return {
        "beta": chosen,
        "rule": (
            "argmin mean max_phase_starvation over beta in {0.5, 1, 2} subject to "
            f"EV travel time <= {ev_guard:g} x best admissible EV time; tie-break: lower "
            "civilian mean wait, then lower beta. Means are equal-weighted over the 8 stress "
            "scenarios and paired seeds 1001-1010."
        ),
        "best_admissible_ev_duration_s": best_ev,
        "feasible_betas": feasible,
        "table": {str(b): dict(table[b]) for b in sorted(table)},
    }


def beta_table_from_pooled(pooled: Iterable[Mapping[str, Any]]) -> dict[float, dict[str, float]]:
    table: dict[float, dict[str, float]] = defaultdict(dict)
    for r in pooled:
        if r["factor"] == "beta" and r["kpi"] in {"max_starvation_s", "ev_duration_s", "civ_wait_mean_s"}:
            table[float(r["level"])][r["kpi"]] = float(r["mean"])
    return {b: v for b, v in table.items() if len(v) == 3}


# ------------------------------------------------------------------------------------------
# Response-curve plots (static PNG + SVG; table view = sensitivity_summary.csv)
# ------------------------------------------------------------------------------------------

_SERIES = ("#2a78d6", "#eb6834", "#1baf7a")  # validated categorical slots 1-3 (light surface)
_MARKERS = ("o", "s", "^")
_INK, _INK2, _MUTED, _GRID, _AXIS, _SURFACE = "#0b0b0b", "#52514e", "#898781", "#e1e0d9", "#c3c2b7", "#fcfcfb"
_KPI_LABEL = {
    "ev_duration_s": "EV travel time (s)",
    "ev_waiting_s": "EV waiting time (s)",
    "civ_wait_mean_s": "Civilian mean wait (s)",
    "ped_wait_mean_s": "Pedestrian mean wait (s)",
    "max_starvation_s": "Max phase starvation (s)",
    "t_settle_paired_s": "T_settle vs B1 (s)",
}
_FACTOR_X = {
    "beta": "Debt weight β (log scale)",
    "tau": "V2X latency τ (ms)",
    "penetration": "CV penetration (%)",
    "step": "Simulation step length (s)",
}


def plot_factor(
    pooled: Sequence[Mapping[str, Any]],
    factor: str,
    out_dir: Path,
    beta_selected: float | None = None,
) -> list[Path]:
    """Small multiples (one panel per KPI) of mean +- 95% CI across paired seeds."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from src.analysis.paper_style import display, save_pdf

    rows = [r for r in pooled if r["factor"] == factor]
    if not rows:
        return []
    variants = sorted({r["variant"] for r in rows if not math.isnan(float(r["level"]))})
    # Colour follows the entity (compensation / sensing mode), never rank; dt encoded by line style
    entity_of = (lambda v: v.split(",")[0]) if factor == "tau" else (lambda v: v)
    entities = sorted({entity_of(v) for v in variants})
    colour = {e: _SERIES[i % len(_SERIES)] for i, e in enumerate(entities)}
    marker = {e: _MARKERS[i % len(_MARKERS)] for i, e in enumerate(entities)}

    fig, axes = plt.subplots(2, 3, figsize=(7.16, 4.9), facecolor=_SURFACE)  # IEEE text width
    for ax, kpi in zip(axes.ravel(), PLOT_KPIS):
        ax.set_facecolor(_SURFACE)
        for v in variants:
            pts = sorted((float(r["level"]), r["mean"], r["ci95_half"]) for r in rows
                         if r["variant"] == v and r["kpi"] == kpi)
            if not pts:
                continue
            x, y, ci = (np.asarray(t, dtype=float) for t in zip(*pts))
            e = entity_of(v)
            dashed = factor == "tau" and "dt=0.5" in v
            # Step length has only two discrete levels: points with CI bars, no connecting line
            style = "none" if factor == "step" else ("--" if dashed else "-")
            ax.errorbar(x, y, yerr=np.nan_to_num(ci), color=colour[e], marker=marker[e], markersize=4,
                        linewidth=1.2, linestyle=style, capsize=2, elinewidth=0.8,
                        markerfacecolor=_SURFACE if dashed else colour[e], label=display(v))
        ref = [r for r in rows if math.isnan(float(r["level"])) and r["kpi"] == kpi]
        for r in ref:
            ax.axhline(r["mean"], color=_MUTED, linewidth=1.2, linestyle=":", label=display(r["variant"]))
        if factor == "beta":
            ax.set_xscale("log", base=2)
            ax.axvspan(0.5, 2.0, color=_GRID, alpha=0.6, linewidth=0, label="admissible β range")
            if beta_selected is not None:
                ax.axvline(beta_selected, color=_INK2, linewidth=1, linestyle="--", label=f"locked β* = {beta_selected:g}")
        ax.set_title(_KPI_LABEL.get(kpi, kpi), color=_INK, fontsize=8.5, loc="left")
        if factor == "step":
            ax.set_xticks(sorted({float(r["level"]) for r in rows if not math.isnan(float(r["level"]))}))
            ax.set_xlim(0.25, 1.25)
        ax.set_xlabel(_FACTOR_X[factor], color=_INK2, fontsize=8)
        ax.grid(True, color=_GRID, linewidth=0.6)
        ax.tick_params(colors=_INK2, labelsize=8)
        for spine in ax.spines.values():
            spine.set_color(_AXIS)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
    handles, labels = axes.ravel()[0].get_legend_handles_labels()
    if len(handles) >= 2:
        fig.legend(handles, labels, loc="lower center", ncol=min(3, len(handles)), frameon=False,
                   fontsize=8, labelcolor=_INK2)
    # No figure title: the caption carries it (mean +- 95% CI across paired seeds; 8 stress scenarios)
    fig.tight_layout(rect=(0, 0.11 if len(handles) >= 2 else 0, 1, 1), w_pad=0.6, h_pad=0.8)
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = [out_dir / f"sensitivity_{factor}.png", out_dir / f"sensitivity_{factor}.svg"]
    fig.savefig(paths[0], dpi=200, facecolor=_SURFACE)
    fig.savefig(paths[1], facecolor=_SURFACE)
    paths.append(save_pdf(fig, out_dir / f"sensitivity_{factor}.pdf"))
    plt.close(fig)
    return paths
