"""R1 journal figures: stratified KPI panel, SLA compliance, Tier-1 vs Tier-2 waiting, Pillar-3 pairs.

Same conventions as `m5_figures`: GW_RTOS displayed as TRIAGE (data ids unchanged), no titles or
footnotes (captions carry them), IEEE two-column width 7.16 in, no text below 8 pt, Type 42 PDFs.
Every value is computed from the per-run KPI table passed in; nothing is typed in by hand.
"""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path

import numpy as np
import pandas as pd
from matplotlib import pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

from src.analysis.m5_figures import AXIS, GRID, INK, INK_2, STYLE, SURFACE, VC_LABEL, _rc, _save
from src.analysis.paper_style import IEEE_TEXT_WIDTH_IN, MIN_FONT_PT, display
from src.analysis.stats_pipeline import ANALYSIS_KPIS, TREATMENT

TB_COLORS = {"testbed_a": "#2a78d6", "testbed_b": "#eb6834"}
TB_SHORT = {"testbed_a": "Testbed A", "testbed_b": "Testbed B"}
SHADE = "#efeee8"


def _marker_kw(c: str, size_scale: float = 1.0) -> dict[str, object]:
    st = STYLE[c]
    hollow = bool(st.get("hollow", False))
    big = c == TREATMENT
    star = 1.45 if st["marker"] == "*" else 1.0  # '*' reads smaller than filled polygons at equal size
    return {"marker": str(st["marker"]), "markersize": (7.0 if big else 4.6) * size_scale * star,
            "markerfacecolor": "none" if hollow else str(st["color"]),
            "markeredgecolor": str(st["color"]) if hollow else SURFACE,
            "markeredgewidth": 1.2 if hollow else 0.6, "zorder": 6 if big else int(st["z"])}


def _controller_legend(fig: plt.Figure, controllers: Sequence[str], ncol: int) -> None:
    handles = [Line2D([], [], linestyle="none", label=display(c), **{k: v for k, v in _marker_kw(c).items()
                                                                     if k != "zorder"}) for c in controllers]
    fig.legend(handles=handles, loc="outside upper center", ncol=ncol, handletextpad=0.2, columnspacing=0.9)


# ------------------------------------------------------------------------------------------
# fig_kpi_stratified_panel
# ------------------------------------------------------------------------------------------

STRATIFIED_KPIS: tuple[str, ...] = ("ev_waiting_s", "civ_wait_mean_s", "max_starvation_s", "spillback_rate")


def kpi_stratified_panel(df: pd.DataFrame, controllers: Sequence[str], out_dir: Path,
                         kpis: Sequence[str] = STRATIFIED_KPIS) -> list[Path]:
    """2 x 2: per KPI, median (marker) and IQR (bar) over all runs of each testbed x V/C cell."""
    _rc()
    vcs = sorted(df["saturation"].unique())
    tbs = ["testbed_a", "testbed_b"]
    gap = 0.6  # extra space between the two testbed halves
    centers = {(tb, vc): i * len(vcs) + j + (gap if i else 0.0) for i, tb in enumerate(tbs) for j, vc in enumerate(vcs)}
    width = 0.84
    step = width / len(controllers)
    off = {c: -width / 2 + step * (k + 0.5) for k, c in enumerate(controllers)}
    q = (df[df["kpi"].isin(kpis) & df["controller"].isin(controllers)]
         .groupby(["kpi", "testbed", "saturation", "controller"])["value"]
         .quantile([0.25, 0.5, 0.75]).unstack())
    fig, axes = plt.subplots(2, 2, figsize=(IEEE_TEXT_WIDTH_IN, 5.0), layout="constrained")
    for idx, (ax, kpi) in enumerate(zip(axes.ravel(), kpis)):
        lo_b = len(vcs) - 0.5 + gap / 2
        ax.axvspan(lo_b, 2 * len(vcs) - 0.5 + gap, color=SHADE, zorder=0, linewidth=0)
        for (tb, vc), x0 in centers.items():
            for c in controllers:
                key = (kpi, tb, vc, c)
                if key not in q.index:
                    continue
                q1, med, q3 = (float(q.loc[key, k]) for k in (0.25, 0.5, 0.75))
                x = x0 + off[c]
                color = str(STYLE[c]["color"])
                ax.plot([x, x], [q1, q3], color=color, linewidth=1.4 if c == TREATMENT else 0.9,
                        alpha=0.9, zorder=3, solid_capstyle="butt")
                ax.plot([x], [med], linestyle="none", **_marker_kw(c))
        ax.set_xticks([centers[k] for k in centers])
        ax.set_xticklabels([VC_LABEL.get(vc, vc).replace("V/C ", "") for _tb, vc in centers])
        ax.set_xlim(-0.6, 2 * len(vcs) - 0.4 + gap)
        ax.grid(axis="x", visible=False)
        ax.set_xlabel("V/C", labelpad=1)
        label, unit, _ = ANALYSIS_KPIS[kpi]
        ax.set_ylabel(f"{label} ({unit})" if unit != "fraction" else label.split(" (")[0])
        ax.text(0.0, 1.02, f"({'abcd'[idx]})", transform=ax.transAxes, fontsize=MIN_FONT_PT + 0.5,
                fontweight="bold", color=INK, va="bottom")
        for i, tb in enumerate(tbs):
            ax.text(np.mean([centers[(tb, vc)] for vc in vcs]), 1.02, TB_SHORT[tb], transform=ax.get_xaxis_transform(),
                    ha="center", va="bottom", fontsize=MIN_FONT_PT, color=INK_2)
    _controller_legend(fig, controllers, ncol=min(len(controllers), 6))
    return _save(fig, out_dir, "fig_kpi_stratified_panel")


# ------------------------------------------------------------------------------------------
# fig_sla_compliance
# ------------------------------------------------------------------------------------------

SLA_PANELS: tuple[tuple[str, str], ...] = (
    ("deadline_k1.50", "Route-normalized, κ = 1.50"),
    ("nfpa_480s_mean", "NFPA 480 s, mean EV travel time"),
    ("nfpa_480s_all", "NFPA 480 s, every EV"),
)


def sla_compliance_figure(flags: pd.DataFrame, controllers: Sequence[str], out_dir: Path,
                          panels: Sequence[tuple[str, str]] = SLA_PANELS) -> list[Path]:
    """Horizontal bars per controller: pass rate (%) on Testbed A and B; diamond + label = both pooled."""
    _rc()
    n = len(controllers)
    fig, axes = plt.subplots(1, len(panels), figsize=(IEEE_TEXT_WIDTH_IN, 0.9 + 0.27 * n), sharey=True,
                             layout="constrained")
    h = 0.36
    for idx, (ax, (crit, label)) in enumerate(zip(axes, panels)):
        for k, c in enumerate(controllers):
            sub = flags[flags["controller"] == c]
            if sub.empty:
                continue
            for tb, dy in (("testbed_a", -h / 2), ("testbed_b", h / 2)):
                v = 100.0 * float(sub.loc[sub["testbed"] == tb, crit].astype(bool).mean())
                ax.barh(k + dy, v, height=h, color=TB_COLORS[tb], alpha=0.85, linewidth=0, zorder=2)
            pooled = 100.0 * float(sub[crit].astype(bool).mean())
            ax.plot([pooled], [k], marker="D", markersize=4.5, color=INK, markeredgecolor=SURFACE,
                    markeredgewidth=0.6, linestyle="none", zorder=4)
            ax.text(103, k, f"{pooled:.1f}", va="center", ha="left", fontsize=MIN_FONT_PT,
                    color=INK, fontweight="bold" if c == TREATMENT else "normal")
        ax.set_xlim(0, 125)
        ax.set_xticks([0, 25, 50, 75, 100])
        ax.spines["bottom"].set_bounds(0, 100)
        ax.grid(axis="y", visible=False)
        ax.set_yticks(range(n))
        ax.set_yticklabels([display(c) for c in controllers])
        ax.set_ylim(n - 0.5, -0.5)
        ax.set_xlabel("Runs meeting the SLA (%)")
        ax.text(0.0, 1.01, f"({'abc'[idx]}) {label}", transform=ax.transAxes, fontsize=MIN_FONT_PT,
                color=INK, va="bottom")
    for lbl in axes[0].get_yticklabels():
        if lbl.get_text() == display(TREATMENT):
            lbl.set_fontweight("bold")
    handles = [Patch(color=TB_COLORS[tb], alpha=0.85, label=TB_SHORT[tb]) for tb in TB_COLORS]
    handles.append(Line2D([], [], marker="D", color=INK, markeredgecolor=SURFACE, linestyle="none",
                          markersize=5, label="Both testbeds pooled (value at right)"))
    fig.legend(handles=handles, loc="outside upper center", ncol=3)
    return _save(fig, out_dir, "fig_sla_compliance")


# ------------------------------------------------------------------------------------------
# fig_tier1_vs_tier2_wait
# ------------------------------------------------------------------------------------------

T1, T2 = "ev_tier1_waiting_s", "ev_tier2_waiting_s"


def tier_wait_figure(df: pd.DataFrame, contrast: pd.DataFrame, controllers: Sequence[str],
                     out_dir: Path) -> list[Path]:
    """(a) mean Tier-1 vs Tier-2 EV waiting per controller, pooled; (b) Testbed A only;
    (c) Cliff's delta Tier-2 vs Tier-1 per controller and testbed, hollow = Holm-non-significant.

    `df` must hold conflict_multiev runs only; `contrast` is `tier_contrast()` output (metric 'waiting').
    """
    _rc()
    n = len(controllers)
    fig, axes = plt.subplots(1, 3, figsize=(IEEE_TEXT_WIDTH_IN, 0.9 + 0.27 * n), sharey=True,
                             layout="constrained")
    wide = df[df["kpi"].isin([T1, T2])].pivot_table(index=["testbed", "scenario", "seed", "controller"],
                                                    columns="kpi", values="value", aggfunc="first").dropna()
    wide = wide.reset_index()
    tier_c = {T1: INK, T2: "#898781"}  # neutral, so they never read as the testbed colours of panel (c)
    for idx, (ax, sub) in enumerate(((axes[0], wide), (axes[1], wide[wide["testbed"] == "testbed_a"]))):
        for k, c in enumerate(controllers):
            g = sub[sub["controller"] == c]
            if g.empty:
                continue
            m1, m2 = float(g[T1].mean()), float(g[T2].mean())
            ax.plot([m1, m2], [k, k], color=AXIS, linewidth=1.6, zorder=2)
            ax.plot([m1], [k], marker="o", markersize=5, color=tier_c[T1], linestyle="none", zorder=3)
            ax.plot([m2], [k], marker="s", markersize=5, color=tier_c[T2], linestyle="none", zorder=3)
        ax.set_xlabel("Mean EV waiting time (s)")
        ax.set_xlim(left=0)
        ax.text(0.0, 1.01, f"({'ab'[idx]}) {'Both testbeds' if idx == 0 else 'Testbed A'}", transform=ax.transAxes,
                fontsize=MIN_FONT_PT, color=INK, va="bottom")
    ax = axes[2]
    ax.axvline(0.0, color=AXIS, linewidth=1.0, zorder=1)
    cw = contrast[(contrast["metric"] == "waiting") & (contrast["stratum_level"] == "testbed")]
    ypos = {c: k for k, c in enumerate(controllers)}
    for tb, dy in (("testbed_a", -0.16), ("testbed_b", 0.16)):
        for _, r in cw[(cw["stratum"] == tb) & cw["controller"].isin(controllers)].iterrows():
            y = ypos[r["controller"]] + dy
            sig = bool(r["p_wilcoxon_holm"] < 0.05)
            ax.plot([0, r["cliffs_delta_t2_vs_t1"]], [y, y], color=TB_COLORS[tb], linewidth=0.9, alpha=0.5, zorder=2)
            ax.scatter([r["cliffs_delta_t2_vs_t1"]], [y], s=20, zorder=3, linewidths=1.0,
                       facecolors=TB_COLORS[tb] if sig else SURFACE, edgecolors=TB_COLORS[tb])
    ax.set_xlim(-1.05, 1.05)
    ax.set_xlabel("Cliff's δ, Tier-2 vs Tier-1 waiting")
    ax.text(0.0, 1.01, "(c) Tier-2 minus Tier-1", transform=ax.transAxes, fontsize=MIN_FONT_PT, color=INK,
            va="bottom")
    axes[0].set_yticks(range(n))
    axes[0].set_yticklabels([display(c) for c in controllers])
    axes[0].set_ylim(n - 0.5, -0.5)
    for a in axes:
        a.grid(axis="y", visible=False)
    handles = [Line2D([], [], marker="o", color=tier_c[T1], linestyle="none", markersize=5, label="Tier-1 EV"),
               Line2D([], [], marker="s", color=tier_c[T2], linestyle="none", markersize=5, label="Tier-2 EV")]
    handles += [Line2D([], [], marker="o", color=TB_COLORS[tb], linestyle="none", markersize=5,
                       label=f"δ {TB_SHORT[tb]}") for tb in TB_COLORS]
    handles.append(Line2D([], [], marker="o", markerfacecolor=SURFACE, markeredgecolor=INK_2, linestyle="none",
                          markersize=5, label="hollow: Holm p ≥ 0.05"))
    fig.legend(handles=handles, loc="outside upper center", ncol=5, columnspacing=0.9, handletextpad=0.2)
    return _save(fig, out_dir, "fig_tier1_vs_tier2_wait")


# ------------------------------------------------------------------------------------------
# fig_pillar3_12pairs
# ------------------------------------------------------------------------------------------

def pillar3_pairs_figure(pairs: pd.DataFrame, out_dir: Path) -> list[Path]:
    """TRIAGE minus A2_NoSpillback per run where PRE_FLUSH_IRQ fired; broken x-axis for far outliers.

    `pairs` columns: testbed, scenario, seed, ev_duration_s, civ_wait_mean_s (TRIAGE minus A2, s).
    """
    _rc()
    pairs = pairs.sort_values(["testbed", "scenario", "seed"]).reset_index(drop=True)
    n = len(pairs)
    # All 12 runs are V/C 1.05 (stated in the caption): label = testbed · EV profile · ped regime · seed
    labels = [f"{TB_SHORT[r.testbed][-1]} · {r.scenario.split('_', 2)[2].replace('_ped_', ' · ').replace('_', '-')}"
              f" · {r.seed}" for r in pairs.itertuples()]
    kpis = ("ev_duration_s", "civ_wait_mean_s")
    fig = plt.figure(figsize=(IEEE_TEXT_WIDTH_IN, 0.9 + 0.24 * n), layout="constrained")
    outer = fig.add_gridspec(1, 2, wspace=0.04)
    for idx, kpi in enumerate(kpis):
        v = pairs[kpi].to_numpy(dtype=float)
        # Far outliers: more than 3x the second-largest magnitude (Testbed A seed 1023 in the M5 data)
        core = np.abs(v) <= 3.0 * np.sort(np.abs(v))[-2] if n > 1 else np.ones(n, dtype=bool)
        lo_c, hi_c = float(min(v[core].min(), 0.0)), float(max(v[core].max(), 0.0))
        pad = 0.08 * (hi_c - lo_c or 1.0)
        far = v[~core]
        inner = outer[idx].subgridspec(1, 2 if far.size else 1, width_ratios=[4, 1] if far.size else [1], wspace=0.08)
        axs = [fig.add_subplot(inner[0, 0])]
        if far.size:
            axs.append(fig.add_subplot(inner[0, 1], sharey=axs[0]))
        for a in axs:
            a.axvline(0.0, color=AXIS, linewidth=1.0, zorder=1)
            colors = np.where(v > 0, "#d03b3b", "#2a78d6")
            a.barh(range(n), v, height=0.6, color=colors, linewidth=0, zorder=2)
            a.grid(axis="y", visible=False)
            a.set_ylim(n - 0.5, -0.5)
        axs[0].set_xlim(lo_c - pad, hi_c + pad)
        if far.size:
            span = max(abs(far.max()), abs(far.min()))
            axs[1].set_xlim(far.min() - 0.12 * span, far.max() + 0.12 * span)
            axs[1].set_xticks([float(np.round(f, -1)) for f in np.unique(far)])
            axs[1].xaxis.set_major_formatter(lambda x, _: f"{x:g}")
            axs[0].spines["right"].set_visible(False)
            axs[1].spines["left"].set_visible(False)
            axs[1].tick_params(axis="y", left=False, labelleft=False)
            for a, xs in ((axs[0], (1.0,)), (axs[1], (0.0,))):  # diagonal break marks
                for x in xs:
                    a.plot([x - 0.02, x + 0.02], [-0.02, 0.02], transform=a.transAxes, color=INK_2,
                           clip_on=False, linewidth=0.9)
            for k in np.flatnonzero(~core):
                axs[1].text(v[k], k + 0.45, f"{v[k]:+.0f}", va="top", ha="center",
                            fontsize=MIN_FONT_PT, color=INK)
        if idx == 0:
            axs[0].set_yticks(range(n))
            axs[0].set_yticklabels(labels)
        else:
            axs[0].tick_params(axis="y", left=False, labelleft=False)
        label, unit, _ = ANALYSIS_KPIS[kpi]
        axs[0].set_xlabel(f"{label} ({unit})\n{display(TREATMENT)} − A2_NoSpillback")
        axs[0].text(0.0, 1.01, f"({'ab'[idx]})", transform=axs[0].transAxes, fontsize=MIN_FONT_PT,
                    color=INK, va="bottom", fontweight="bold")
    return _save(fig, out_dir, "fig_pillar3_12pairs")
