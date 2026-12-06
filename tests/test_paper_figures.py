"""Journal-figure conventions: display labels, PDF font embedding, per-testbed Pareto, starvation ECDF."""

from __future__ import annotations

import re
from pathlib import Path

import numpy as np
import pandas as pd

from src.analysis import m5_figures
from src.analysis.paper_style import display


def _pdf_size_in(path: Path) -> tuple[float, float]:
    b = path.read_bytes()
    mb = re.search(rb"/MediaBox \[ ?([\d. ]+)\]", b)
    assert mb is not None
    w, h = (float(v) / 72.0 for v in mb.group(1).split()[2:4])
    return w, h


def _toy_runs() -> pd.DataFrame:
    rng = np.random.default_rng(0)
    rows = []
    for tb in ("testbed_a", "testbed_b"):
        for vc in ("vc_040", "vc_082", "vc_105"):
            for c in ("GW_RTOS", "A1_NoDebt", "B4_Greedy18s"):
                for seed in range(5):
                    for kpi in ("ev_duration_s", "civ_wait_mean_s", "max_starvation_s"):
                        rows.append({"testbed": tb, "saturation": vc, "scenario": f"{vc}_x", "controller": c,
                                     "seed": seed, "kpi": kpi, "value": float(rng.uniform(50, 500))})
    return pd.DataFrame(rows)


def test_display_maps_only_rendered_text() -> None:
    assert display("GW_RTOS") == "TRIAGE"
    assert display("GW_RTOS sensitivity, B4_Greedy18s") == "TRIAGE sensitivity, B4_Greedy18s"
    assert display("A1_NoDebt") == "A1_NoDebt"


def test_pareto_one_figure_per_testbed_with_type42_pdf(tmp_path: Path) -> None:
    df = _toy_runs()
    paths = m5_figures.pareto_figure(df, "civ_wait_mean_s", ["GW_RTOS", "A1_NoDebt", "B4_Greedy18s"], tmp_path)
    pdfs = sorted(p for p in paths if p.suffix == ".pdf")
    assert [p.name for p in pdfs] == ["pareto_ev_duration_s_vs_civ_wait_mean_s_testbed_a.pdf",
                                      "pareto_ev_duration_s_vs_civ_wait_mean_s_testbed_b.pdf"]
    for p in pdfs:
        b = p.read_bytes()
        assert b"/FontFile2" in b and b"/Type3" not in b
        assert abs(_pdf_size_in(p)[0] - 7.16) < 0.01


def test_starvation_ecdf_one_column(tmp_path: Path) -> None:
    paths = m5_figures.starvation_ecdf_figure(_toy_runs(), tmp_path)
    pdf = next(p for p in paths if p.suffix == ".pdf")
    assert pdf.name == "fig_starvation_ecdf.pdf"
    assert abs(_pdf_size_in(pdf)[0] - 3.5) < 0.01


def test_r1_figures_render_at_text_width(tmp_path: Path) -> None:
    from src.analysis import paper_figures
    from src.analysis.stats_pipeline import sla_flags

    rng = np.random.default_rng(1)
    rows = []
    ctrls = ["GW_RTOS", "A2_NoSpillback", "B6_MaxPressure"]
    for tb in ("testbed_a", "testbed_b"):
        for vc in ("vc_040", "vc_105"):
            for c in ctrls:
                for seed in range(4):
                    scn = f"{vc}_conflict_multiev_ped_los_e"
                    vals = {"ev_waiting_s": rng.uniform(0, 50), "civ_wait_mean_s": rng.uniform(10, 90),
                            "max_starvation_s": rng.uniform(50, 300), "spillback_rate": rng.uniform(0, 0.3),
                            "ev_duration_s": rng.uniform(300, 600), "ev_time_loss_s": rng.uniform(10, 200),
                            "ev_duration_max_s": rng.uniform(400, 700), "ev_unfinished": 0.0,
                            "ev_tier1_waiting_s": rng.uniform(0, 30), "ev_tier2_waiting_s": rng.uniform(0, 60)}
                    for kpi, v in vals.items():
                        rows.append({"testbed": tb, "scenario": scn, "saturation": vc,
                                     "ev_profile": "conflict_multiev", "ped_regime": "ped_los_e", "controller": c,
                                     "seed": seed, "kpi": kpi, "value": float(v), "status": "ok"})
    df = pd.DataFrame(rows)
    from src.analysis.stats_pipeline import strata, tier_contrast

    tc = tier_contrast(df, strata(df, ("overall", "testbed")), ctrls)
    pairs = pd.DataFrame({"testbed": ["testbed_a", "testbed_b", "testbed_b"], "scenario": ["vc_105_burst_3ev_ped_los_e"] * 3,
                          "seed": [1, 2, 3], "ev_duration_s": [300.0, -5.0, 8.0], "civ_wait_mean_s": [2.0, -1.0, 1.5]})
    made = (paper_figures.kpi_stratified_panel(df, ctrls, tmp_path)
            + paper_figures.sla_compliance_figure(sla_flags(df), ctrls, tmp_path)
            + paper_figures.tier_wait_figure(df, tc, ctrls, tmp_path)
            + paper_figures.pillar3_pairs_figure(pairs, tmp_path))
    pdfs = [p for p in made if p.suffix == ".pdf"]
    assert {p.stem for p in pdfs} == {"fig_kpi_stratified_panel", "fig_sla_compliance", "fig_tier1_vs_tier2_wait",
                                       "fig_pillar3_12pairs"}
    for p in pdfs:
        assert abs(_pdf_size_in(p)[0] - 7.16) < 0.01
        assert b"/FontFile2" in p.read_bytes()
