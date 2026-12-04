"""M5 publication figures: Pareto trade-off small multiples and a Cliff's-delta effect-size plot.

Colour follows a validated categorical palette under its all-pairs cap of three hues (scatter
plots put every pair of series side by side): GW_RTOS blue, A1_NoDebt orange, A2_NoSpillback aqua.
The five baselines share muted gray and are told apart by marker shape and the legend, so identity
never rests on colour alone. Figures are written as 300-dpi PNG and SVG.
"""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import pandas as pd  # noqa: E402
from matplotlib.lines import Line2D  # noqa: E402

from src.analysis.stats_pipeline import ANALYSIS_KPIS, TREATMENT, pareto_front  # noqa: E402

SURFACE = "#fcfcfb"
INK = "#0b0b0b"
INK_2 = "#52514e"
MUTED = "#898781"
GRID = "#e1e0d9"
AXIS = "#c3c2b7"

STYLE: dict[str, dict[str, object]] = {
    # GW_RTOS is drawn first and largest; smaller marks sit on top so coincident points stay visible.
    # A2_NoSpillback is hollow because it coincides with GW_RTOS except where Pillar 3 fired.
    "GW_RTOS": {"color": "#2a78d6", "marker": "o", "size": 150, "z": 3},
    "A1_NoDebt": {"color": "#eb6834", "marker": "D", "size": 40, "z": 6},
    "A2_NoSpillback": {"color": "#1baf7a", "marker": "D", "size": 70, "z": 7, "hollow": True},
    "B1_FT": {"color": MUTED, "marker": "s", "size": 55, "z": 4},
    "B2_ActEVP": {"color": MUTED, "marker": "^", "size": 60, "z": 4},
    "B3_FullEVP": {"color": MUTED, "marker": "v", "size": 60, "z": 4},
    "B4_Greedy18s": {"color": MUTED, "marker": "P", "size": 60, "z": 4},
    "B5_SDTLP": {"color": MUTED, "marker": "X", "size": 60, "z": 4},
}
TESTBED_LABEL = {"testbed_a": "Testbed A (4-intersection arterial)", "testbed_b": "Testbed B (Baguio CBD)"}
VC_LABEL = {"vc_040": "V/C 0.40", "vc_082": "V/C 0.82", "vc_105": "V/C 1.05"}


def _rc() -> None:
    plt.rcParams.update({
        "font.family": ["Segoe UI", "DejaVu Sans"], "font.size": 9, "axes.titlesize": 9.5,
        "axes.labelsize": 9, "axes.edgecolor": AXIS, "axes.labelcolor": INK_2, "axes.facecolor": SURFACE,
        "figure.facecolor": SURFACE, "xtick.color": INK_2, "ytick.color": INK_2, "axes.grid": True,
        "grid.color": GRID, "grid.linewidth": 0.6, "axes.spines.top": False, "axes.spines.right": False,
        "svg.fonttype": "none", "legend.frameon": False,
    })


def _save(fig: plt.Figure, out_dir: Path, stem: str) -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = [out_dir / f"{stem}.png", out_dir / f"{stem}.svg"]
    fig.savefig(paths[0], dpi=300, bbox_inches="tight")
    # Deterministic SVG (fixed element-id salt, no timestamp) so unchanged data gives unchanged files
    with plt.rc_context({"svg.hashsalt": "greenwave-rtos-m5"}):
        fig.savefig(paths[1], bbox_inches="tight", metadata={"Date": None})
    plt.close(fig)
    return paths


def _legend_handles(controllers: Sequence[str]) -> list[Line2D]:
    return [Line2D([], [], linestyle="none", marker=str(STYLE[c]["marker"]), markersize=7,
                   markerfacecolor="none" if STYLE[c].get("hollow") else str(STYLE[c]["color"]),
                   markeredgecolor=str(STYLE[c]["color"]) if STYLE[c].get("hollow") else SURFACE,
                   markeredgewidth=1.5 if STYLE[c].get("hollow") else 1.0, label=c)
            for c in controllers]


def pareto_figure(df: pd.DataFrame, y_kpi: str, controllers: Sequence[str], out_dir: Path,
                  x_kpi: str = "ev_duration_s") -> list[Path]:
    """2 x 3 small multiples (testbed x V/C): controller means, Pareto front as a step line."""
    _rc()
    tbs = sorted(df["testbed"].unique())
    vcs = sorted(df["saturation"].unique())
    fig, axes = plt.subplots(len(tbs), len(vcs), figsize=(10.5, 6.4), squeeze=False)
    for i, tb in enumerate(tbs):
        for j, vc in enumerate(vcs):
            ax = axes[i][j]
            sub = df[(df["testbed"] == tb) & (df["saturation"] == vc) & df["kpi"].isin([x_kpi, y_kpi])]
            means = sub.groupby(["controller", "kpi"])["value"].mean().unstack("kpi")
            pts = {c: (float(means.loc[c, x_kpi]), float(means.loc[c, y_kpi])) for c in controllers
                   if c in means.index}
            front = sorted((pts[c] for c in pareto_front(pts)), key=lambda p: p[0])
            if len(front) > 1:
                fx, fy = zip(*front)
                ax.step(fx, fy, where="post", color=MUTED, linewidth=1.0, linestyle="--", zorder=2)
            for c, (x, y) in pts.items():
                st = STYLE[c]
                hollow = bool(st.get("hollow", False))
                ax.scatter([x], [y], s=float(st["size"]), marker=str(st["marker"]),
                           facecolors="none" if hollow else str(st["color"]),
                           edgecolors=str(st["color"]) if hollow else SURFACE,
                           linewidths=1.6 if hollow else 1.5, zorder=int(st["z"]))
            if TREATMENT in pts:
                gx, gy = pts[TREATMENT]
                ax.annotate("GW_RTOS", (gx, gy), xytext=(6, 6), textcoords="offset points",
                            fontsize=8, color=INK, fontweight="bold", zorder=7)
            ax.set_title(f"{TESTBED_LABEL[tb].split(' (')[0]} · {VC_LABEL.get(vc, vc)}", color=INK, loc="left")
            if i == len(tbs) - 1:
                ax.set_xlabel(f"{ANALYSIS_KPIS[x_kpi][0]} ({ANALYSIS_KPIS[x_kpi][1]}, mean)")
            if j == 0:
                ax.set_ylabel(f"{ANALYSIS_KPIS[y_kpi][0]}\n({ANALYSIS_KPIS[y_kpi][1]}, mean)")
    fig.legend(handles=_legend_handles(controllers), loc="upper center", ncol=len(controllers),
               bbox_to_anchor=(0.5, 1.035), fontsize=8, handletextpad=0.3, columnspacing=1.1)
    fig.text(0.5, -0.045, "Each point: controller mean over 3 EV profiles x 2 pedestrian regimes x 30 paired seeds "
             "(180 runs). Dashed step: Pareto front (both axes minimized). Lower-left is better.\n"
             "A2_NoSpillback (hollow) coincides with GW_RTOS except in the 12 runs where Pillar 3 fired; "
             "smaller marks are drawn over GW_RTOS so overlapping controllers stay visible.",
             ha="center", color=INK_2, fontsize=8)
    fig.tight_layout()
    return _save(fig, out_dir, f"pareto_{x_kpi}_vs_{y_kpi}")


def effect_size_figure(pairwise: pd.DataFrame, kpis: Sequence[str], comparators: Sequence[str],
                       out_dir: Path) -> list[Path]:
    """Cliff's delta (comparator vs GW_RTOS) per KPI, one row per comparator, Testbed A vs B.

    Filled markers: Holm-adjusted Wilcoxon p < 0.05. Positive delta = GW_RTOS lower (better).
    """
    _rc()
    sub = pairwise[pairwise["stratum_level"] == "testbed"]
    ncols = 3
    nrows = int(np.ceil(len(kpis) / ncols))
    fig, axes = plt.subplots(nrows, ncols, figsize=(10.5, 2.9 * nrows), squeeze=False, sharey=True)
    colors = {"testbed_a": "#2a78d6", "testbed_b": "#eb6834"}
    offsets = {"testbed_a": -0.14, "testbed_b": 0.14}
    ypos = {c: k for k, c in enumerate(comparators)}
    for idx, kpi in enumerate(kpis):
        ax = axes[idx // ncols][idx % ncols]
        ax.axvline(0.0, color=AXIS, linewidth=1.0, zorder=1)
        for tb, color in colors.items():
            s = sub[(sub["kpi"] == kpi) & (sub["stratum"] == tb)]
            for _, r in s.iterrows():
                y = ypos[r["comparator"]] + offsets[tb]
                sig = bool(r["significant_holm"])
                ax.plot([0, r["cliffs_delta"]], [y, y], color=color, linewidth=1.0, alpha=0.5, zorder=2)
                ax.scatter([r["cliffs_delta"]], [y], s=34, marker="o", zorder=3, linewidths=1.3,
                           facecolors=color if sig else SURFACE, edgecolors=color)
        ax.set_xlim(-1.05, 1.05)
        ax.set_yticks(range(len(comparators)))
        ax.set_yticklabels(comparators)
        ax.invert_yaxis()
        ax.set_title(ANALYSIS_KPIS[kpi][0], color=INK, loc="left")
        ax.set_xlabel("Cliff's δ  (← comparator better · GW_RTOS better →)", fontsize=8)
    for k in range(len(kpis), nrows * ncols):
        axes[k // ncols][k % ncols].set_visible(False)
    handles = [Line2D([], [], linestyle="none", marker="o", markersize=6, markerfacecolor=c,
                      markeredgecolor=c, label=TESTBED_LABEL[tb]) for tb, c in colors.items()]
    handles.append(Line2D([], [], linestyle="none", marker="o", markersize=6, markerfacecolor=SURFACE,
                          markeredgecolor=INK_2, label="hollow: not significant (Holm-Wilcoxon p ≥ 0.05)"))
    fig.legend(handles=handles, loc="upper center", ncol=3, bbox_to_anchor=(0.5, 1.03), fontsize=8)
    fig.tight_layout()
    return _save(fig, out_dir, "cliffs_delta_gw_vs_comparators")
