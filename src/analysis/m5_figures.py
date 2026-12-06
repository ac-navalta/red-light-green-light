"""M5 publication figures: Pareto trade-off small multiples and a Cliff's-delta effect-size plot.

Colour follows a validated categorical palette under its all-pairs cap of three hues (scatter
plots put every pair of series side by side): GW_RTOS blue, A1_NoDebt orange, A2_NoSpillback aqua.
The five baselines share muted gray and are told apart by marker shape and the legend, so identity
never rests on colour alone. Figures are written as 300-dpi PNG, SVG and a vector PDF with embedded
TrueType fonts, sized for IEEE two-column layout with no text below 8 pt. GW_RTOS is displayed as
"TRIAGE"; data ids are unchanged. Figures carry no titles: captions do.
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
from matplotlib.ticker import FuncFormatter, LogLocator, NullFormatter  # noqa: E402

from src.analysis.paper_style import (  # noqa: E402
    IEEE_COLUMN_WIDTH_IN,
    IEEE_TEXT_WIDTH_IN,
    MIN_FONT_PT,
    display,
    save_pdf,
)
from src.analysis.stats_pipeline import ANALYSIS_KPIS, TREATMENT, pareto_front  # noqa: E402

SURFACE = "#fcfcfb"
INK = "#0b0b0b"
INK_2 = "#52514e"
MUTED = "#898781"
GRID = "#e1e0d9"
AXIS = "#c3c2b7"
R1_MP = "#8a5cd0"
R1_A3 = "#a87b00"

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
    # R1 additions: the two max-pressure baselines share one colour (told apart by marker); A3 its own
    "B6_MaxPressure": {"color": R1_MP, "marker": "h", "size": 60, "z": 5},
    "B7_DelayMP": {"color": R1_MP, "marker": "*", "size": 80, "z": 5},
    "A3_NoR2": {"color": R1_A3, "marker": "d", "size": 55, "z": 5},
}
TESTBED_LABEL = {"testbed_a": "Testbed A (4-intersection arterial)", "testbed_b": "Testbed B (Baguio CBD)"}
VC_LABEL = {"vc_040": "V/C 0.40", "vc_082": "V/C 0.82", "vc_105": "V/C 1.05"}


def _rc() -> None:
    plt.rcParams.update({
        "font.family": ["DejaVu Sans"], "font.size": MIN_FONT_PT, "axes.titlesize": 8.5,
        "axes.labelsize": MIN_FONT_PT, "xtick.labelsize": MIN_FONT_PT, "ytick.labelsize": MIN_FONT_PT,
        "legend.fontsize": MIN_FONT_PT, "axes.edgecolor": AXIS, "axes.labelcolor": INK_2,
        "axes.facecolor": SURFACE, "figure.facecolor": SURFACE, "xtick.color": INK_2, "ytick.color": INK_2,
        "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.6, "axes.spines.top": False,
        "axes.spines.right": False, "svg.fonttype": "none", "legend.frameon": False,
        "pdf.fonttype": 42, "ps.fonttype": 42,
    })


def _save(fig: plt.Figure, out_dir: Path, stem: str) -> list[Path]:
    """PNG + SVG + PDF at the figure's own size (no tight-bbox crop, so the width stays exact)."""
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = [out_dir / f"{stem}.png", out_dir / f"{stem}.svg"]
    fig.savefig(paths[0], dpi=300)
    # Deterministic SVG (fixed element-id salt, no timestamp) so unchanged data gives unchanged files
    with plt.rc_context({"svg.hashsalt": "greenwave-rtos-m5"}):
        fig.savefig(paths[1], metadata={"Date": None})
    paths.append(save_pdf(fig, out_dir / f"{stem}.pdf"))
    plt.close(fig)
    return paths


def _legend_handles(controllers: Sequence[str]) -> list[Line2D]:
    return [Line2D([], [], linestyle="none", marker=str(STYLE[c]["marker"]), markersize=6,
                   markerfacecolor="none" if STYLE[c].get("hollow") else str(STYLE[c]["color"]),
                   markeredgecolor=str(STYLE[c]["color"]) if STYLE[c].get("hollow") else SURFACE,
                   markeredgewidth=1.3 if STYLE[c].get("hollow") else 0.8, label=display(c))
            for c in controllers]


def pareto_figure(df: pd.DataFrame, y_kpi: str, controllers: Sequence[str], out_dir: Path,
                  x_kpi: str = "ev_duration_s") -> list[Path]:
    """One figure per testbed, one panel per V/C level (3 panels): controller means, Pareto front as a step.

    Written as pareto_<x>_vs_<y>_<testbed>.{png,svg,pdf} at the IEEE two-column text width.
    """
    _rc()
    vcs = sorted(df["saturation"].unique())
    paths: list[Path] = []
    for tb in sorted(df["testbed"].unique()):
        fig, axes = plt.subplots(1, len(vcs), figsize=(IEEE_TEXT_WIDTH_IN, 2.75), squeeze=False,
                                 layout="constrained")
        for j, vc in enumerate(vcs):
            ax = axes[0][j]
            sub = df[(df["testbed"] == tb) & (df["saturation"] == vc) & df["kpi"].isin([x_kpi, y_kpi])]
            means = sub.groupby(["controller", "kpi"])["value"].mean().unstack("kpi")
            pts = {c: (float(means.loc[c, x_kpi]), float(means.loc[c, y_kpi])) for c in controllers
                   if c in means.index}
            front = sorted((pts[c] for c in pareto_front(pts)), key=lambda p: p[0])
            if len(front) > 1:
                fx, fy = zip(*front)
                ax.step(fx, fy, where="post", color=MUTED, linewidth=0.9, linestyle="--", zorder=2)
            for c, (x, y) in pts.items():
                st = STYLE[c]
                hollow = bool(st.get("hollow", False))
                ax.scatter([x], [y], s=0.6 * float(st["size"]), marker=str(st["marker"]),
                           facecolors="none" if hollow else str(st["color"]),
                           edgecolors=str(st["color"]) if hollow else SURFACE,
                           linewidths=1.3 if hollow else 1.0, zorder=int(st["z"]))
            if TREATMENT in pts:
                gx, gy = pts[TREATMENT]
                ax.annotate(display(TREATMENT), (gx, gy), xytext=(5, 5), textcoords="offset points",
                            fontsize=MIN_FONT_PT, color=INK, fontweight="bold", zorder=8)
            ax.set_title(VC_LABEL.get(vc, vc), color=INK, loc="left")
            ax.set_xlabel(f"{ANALYSIS_KPIS[x_kpi][0]} ({ANALYSIS_KPIS[x_kpi][1]})")
            if j == 0:
                ax.set_ylabel(f"{ANALYSIS_KPIS[y_kpi][0]} ({ANALYSIS_KPIS[y_kpi][1]})")
        fig.legend(handles=_legend_handles(controllers), loc="outside upper center",
                   ncol=min(len(controllers), 4), handletextpad=0.2, columnspacing=1.0)
        paths += _save(fig, out_dir, f"pareto_{x_kpi}_vs_{y_kpi}_{tb}")
    return paths


def effect_size_figure(pairwise: pd.DataFrame, kpis: Sequence[str], comparators: Sequence[str],
                       out_dir: Path) -> list[Path]:
    """Cliff's delta (comparator vs GW_RTOS) per KPI, one row per comparator, Testbed A vs B.

    Filled markers: Holm-adjusted Wilcoxon p < 0.05. Positive delta = GW_RTOS lower (better).
    """
    _rc()
    sub = pairwise[pairwise["stratum_level"] == "testbed"]
    ncols = 3
    nrows = int(np.ceil(len(kpis) / ncols))
    fig, axes = plt.subplots(nrows, ncols, figsize=(IEEE_TEXT_WIDTH_IN, 0.6 + (0.24 * len(comparators) + 0.75) * nrows),
                             squeeze=False, sharey=True, layout="constrained")
    colors = {"testbed_a": "#2a78d6", "testbed_b": "#eb6834"}
    offsets = {"testbed_a": -0.16, "testbed_b": 0.16}
    ypos = {c: k for k, c in enumerate(comparators)}
    for idx, kpi in enumerate(kpis):
        ax = axes[idx // ncols][idx % ncols]
        ax.axvline(0.0, color=AXIS, linewidth=1.0, zorder=1)
        for tb, color in colors.items():
            s = sub[(sub["kpi"] == kpi) & (sub["stratum"] == tb) & sub["comparator"].isin(comparators)]
            for _, r in s.iterrows():
                y = ypos[r["comparator"]] + offsets[tb]
                sig = bool(r["significant_holm"])
                ax.plot([0, r["cliffs_delta"]], [y, y], color=color, linewidth=0.9, alpha=0.5, zorder=2)
                ax.scatter([r["cliffs_delta"]], [y], s=20, marker="o", zorder=3, linewidths=1.0,
                           facecolors=color if sig else SURFACE, edgecolors=color)
        ax.set_xlim(-1.05, 1.05)
        ax.set_yticks(range(len(comparators)))
        ax.set_yticklabels([display(c) for c in comparators])
        ax.set_ylim(len(comparators) - 0.5, -0.5)
        ax.set_title(ANALYSIS_KPIS[kpi][0], color=INK, loc="left")
        if idx // ncols == nrows - 1:
            ax.set_xlabel(f"Cliff's δ (← comparator · {display(TREATMENT)} →)")
    for k in range(len(kpis), nrows * ncols):
        axes[k // ncols][k % ncols].set_visible(False)
    handles = [Line2D([], [], linestyle="none", marker="o", markersize=5, markerfacecolor=c,
                      markeredgecolor=c, label=TESTBED_LABEL[tb]) for tb, c in colors.items()]
    handles.append(Line2D([], [], linestyle="none", marker="o", markersize=5, markerfacecolor=SURFACE,
                          markeredgecolor=INK_2, label="hollow: not significant (Holm–Wilcoxon p ≥ 0.05)"))
    fig.legend(handles=handles, loc="outside upper center", ncol=3)
    return _save(fig, out_dir, "cliffs_delta_gw_vs_comparators")


ECDF_CONTROLLERS: tuple[str, ...] = ("GW_RTOS", "A1_NoDebt", "B4_Greedy18s")
ECDF_COLORS: dict[str, str] = {"GW_RTOS": "#2a78d6", "A1_NoDebt": "#eb6834", "B4_Greedy18s": INK_2}
VC_LINESTYLE: dict[str, object] = {"vc_040": ":", "vc_082": "--", "vc_105": "-"}


def starvation_ecdf_figure(df: pd.DataFrame, out_dir: Path, kpi: str = "max_starvation_s",
                           controllers: Sequence[str] = ECDF_CONTROLLERS) -> list[Path]:
    """ECDF of per-run max phase starvation, one panel per testbed; colour = controller, line style = V/C.

    Every run (all EV profiles, pedestrian regimes and seeds) of each controller x V/C cell enters once.
    One-column width (3.5 in).
    """
    _rc()
    tbs = sorted(df["testbed"].unique())
    vcs = sorted(df["saturation"].unique())
    fig, axes = plt.subplots(1, len(tbs), figsize=(IEEE_COLUMN_WIDTH_IN, 2.7), sharey=True, squeeze=False,
                             layout="constrained")
    for j, tb in enumerate(tbs):
        ax = axes[0][j]
        for c in controllers:
            for vc in vcs:
                v = np.sort(df[(df["testbed"] == tb) & (df["saturation"] == vc) & (df["controller"] == c)
                               & (df["kpi"] == kpi)]["value"].to_numpy(dtype=float))
                v = v[np.isfinite(v)]
                if v.size == 0:
                    continue
                ax.step(np.concatenate([[v[0]], v]), np.arange(v.size + 1) / v.size, where="post",
                        color=ECDF_COLORS.get(c, MUTED), linestyle=VC_LINESTYLE.get(vc, "-"), linewidth=1.1)
        ax.set_title(TESTBED_LABEL[tb].split(" (")[0], color=INK, loc="left")
        ax.set_xlabel(f"{ANALYSIS_KPIS[kpi][0]} ({ANALYSIS_KPIS[kpi][1]})")
        ax.set_ylim(0, 1.02)
        ax.set_xscale("log")  # Testbed A spans ~100-3,300 s; a log axis keeps the bulk readable
        lo, hi = ax.dataLim.intervalx
        ax.xaxis.set_major_locator(LogLocator(base=10, subs=(1.0, 3.0) if hi / lo > 10 else (1.0, 2.0, 5.0)))
        ax.xaxis.set_major_formatter(FuncFormatter(lambda x, _: f"{x:g}"))
        ax.xaxis.set_minor_formatter(NullFormatter())
        if j == 0:
            ax.set_ylabel("Fraction of runs")
    handles = [Line2D([], [], color=ECDF_COLORS.get(c, MUTED), linewidth=1.4, label=display(c)) for c in controllers]
    handles += [Line2D([], [], color=MUTED, linestyle=VC_LINESTYLE.get(vc, "-"), linewidth=1.1,
                       label=VC_LABEL.get(vc, vc)) for vc in vcs]
    # Two legend columns (filled column-first): controllers (colour) | V/C levels (line style)
    fig.legend(handles=handles, loc="outside upper center", ncol=2, handlelength=2.2, columnspacing=1.5,
               handletextpad=0.4)
    return _save(fig, out_dir, "fig_starvation_ecdf")
