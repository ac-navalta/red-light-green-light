"""Milestone 4 verification: sensitivity sweep design, paired pooling, beta rule, and plots."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from src.analysis.sensitivity import (
    SENS_SCENARIOS,
    SENS_SEEDS,
    beta_table_from_pooled,
    build_jobs,
    design_points,
    plot_factor,
    select_beta,
    summarize,
)


def test_stage_gating_requires_locked_beta() -> None:
    assert len(design_points(["beta"], beta_locked=None)) == 5
    with pytest.raises(ValueError, match="locked beta"):
        design_points(["tau"], beta_locked=None)


def test_sweep_design_shares_reference_runs_and_pairs_b1() -> None:
    pts = design_points(["beta", "tau", "penetration", "step"], beta_locked=1.0)
    jobs, tag_map = build_jobs(pts, scenarios=SENS_SCENARIOS[:1], seeds=SENS_SEEDS[:1])
    gw_tags = sorted({j.config_tag for j in jobs if j.controller == "GW_RTOS"})
    # beta(5) + tau dt1 (6 non-zero) + tau dt0.5 (2 non-zero; tau=0 @0.5 == step point)
    # + penetration (8) + step 0.5 (1); beta=1, tau=0, E2 reference and dt=1 all share "base".
    assert len(gw_tags) == 5 + 6 + 2 + 8 + 1
    base_points = {(p.factor, p.variant) for p in tag_map["base"]}
    assert ("beta", "GW_RTOS") in base_points
    assert ("penetration", "e2_250m (reference)") in base_points
    assert ("step", "GW_RTOS") in base_points
    assert ("tau", "compensated, dt=1 s") in base_points and ("tau", "uncompensated, dt=1 s") in base_points
    # Paired non-EVP baselines for T_settle at both step lengths
    assert {j.config_tag for j in jobs if j.controller == "B1_FT"} == {"base", "dt0.5"}
    # Compensation flag only appears where tau > 0
    assert "lc0_dt0.5_tau0.5" in gw_tags and "lc0_tau0.1" in gw_tags and "dt0.5_tau0.5" in gw_tags
    assert "fusion" in " ".join(gw_tags) and "v2x_only" in " ".join(gw_tags)


def test_full_sensitivity_matrix_size() -> None:
    stage1, _ = build_jobs(design_points(["beta"], None))
    assert len(stage1) == 8 * 10 * (5 + 1)  # 5 beta levels + paired B1_FT
    stage2, _ = build_jobs(design_points(["tau", "penetration", "step"], beta_locked=1.0))
    assert len(stage2) == 8 * 10 * (1 + 6 + 2 + 8 + 1 + 2)  # incl. B1_FT at dt 1.0 and 0.5


@pytest.mark.parametrize(
    ("table", "expected"),
    [
        # Lowest starvation (beta=2) is feasible -> chosen
        ({0.5: (300, 250, 80), 1.0: (200, 252, 80), 2.0: (150, 255, 82)}, 2.0),
        # beta=2 violates the +5% EV guard (best 250 -> limit 262.5) -> next best beta=1
        ({0.5: (300, 250, 80), 1.0: (200, 252, 80), 2.0: (150, 270, 82)}, 1.0),
        # Starvation tie -> lower civilian wait wins
        ({0.5: (200, 250, 79), 1.0: (200, 250, 78), 2.0: (210, 250, 70)}, 1.0),
    ],
)
def test_beta_selection_rule(table: dict, expected: float) -> None:
    t = {b: {"max_starvation_s": s, "ev_duration_s": e, "civ_wait_mean_s": c} for b, (s, e, c) in table.items()}
    t[0.25] = {"max_starvation_s": 1.0, "ev_duration_s": 1.0, "civ_wait_mean_s": 1.0}  # Inadmissible
    assert select_beta(t)["beta"] == expected


def test_beta_selection_refuses_missing_admissible_level() -> None:
    with pytest.raises(ValueError):
        select_beta({1.0: {"max_starvation_s": 1, "ev_duration_s": 1, "civ_wait_mean_s": 1}})


def _synthetic_rows(pts, tag_map, n_scn: int = 2, seeds=(1, 2, 3)) -> list[dict]:
    rows = []
    for tag, plist in tag_map.items():
        p = plist[0]
        for s_i, scn in enumerate([f"s{i}" for i in range(n_scn)]):
            for seed in seeds:
                for kpi in ("ev_duration_s", "max_starvation_s", "civ_wait_mean_s", "ev_waiting_s",
                            "ped_wait_mean_s", "t_settle_paired_s"):
                    lvl = 1.0 if math.isnan(p.level) else p.level
                    rows.append({"controller": "GW_RTOS", "config_tag": tag, "testbed": "testbed_a",
                                 "scenario": scn, "seed": seed, "kpi": kpi,
                                 "value": 100.0 + 10 * lvl + s_i + seed})
    return rows


def test_summarize_pools_by_seed_over_complete_scenarios_and_plots(tmp_path: Path) -> None:
    pts = design_points(["beta", "tau", "penetration", "step"], beta_locked=1.0)
    _, tag_map = build_jobs(pts, scenarios=SENS_SCENARIOS[:1], seeds=(1,))
    rows = _synthetic_rows(pts, tag_map)
    pooled, per_scn = summarize(rows, tag_map, n_scenarios=2)
    r = next(x for x in pooled if x["factor"] == "beta" and x["level"] == 2.0 and x["kpi"] == "ev_duration_s")
    # per-seed value = mean over 2 scenarios of (120 + s_i + seed) = 120.5 + seed -> mean over seeds 1..3
    assert r["mean"] == pytest.approx(122.5)
    assert r["n_seeds"] == 3 and r["ci95_half"] > 0
    assert any(x["scenario"] == "testbed_a/s1" for x in per_scn)

    # A seed missing one scenario is dropped from the pooled cell (and counted), never imputed
    partial = [x for x in rows if not (x["seed"] == 3 and x["scenario"] == "s1")]
    pooled_p, _ = summarize(partial, tag_map, n_scenarios=2)
    rp = next(x for x in pooled_p if x["factor"] == "beta" and x["level"] == 2.0 and x["kpi"] == "ev_duration_s")
    assert rp["n_seeds"] == 2 and rp["seeds_dropped_incomplete"] == 1

    assert set(beta_table_from_pooled(pooled)) == {0.25, 0.5, 1.0, 2.0, 4.0}
    for factor in ("beta", "tau", "penetration", "step"):
        paths = plot_factor(pooled, factor, tmp_path, beta_selected=1.0 if factor == "beta" else None)
        assert all(p.exists() and p.stat().st_size > 0 for p in paths)
