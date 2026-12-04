"""Milestone 5 verification: statistical pipeline primitives (no SUMO required)."""

from __future__ import annotations

import itertools

import numpy as np
import pandas as pd
import pytest

from src.analysis.stats_pipeline import (
    apply_kpi_exclusions,
    cliffs_delta,
    cliffs_magnitude,
    dominates,
    friedman,
    pairwise_table,
    pareto_front,
    strata,
)

CTRLS = ["GW_RTOS", "B1_FT", "B3_FullEVP"]


def _naive_delta(x: list[float], y: list[float]) -> float:
    s = sum((a > b) - (a < b) for a, b in itertools.product(x, y))
    return s / (len(x) * len(y))


def test_cliffs_delta_matches_definition_with_ties() -> None:
    rng = np.random.default_rng(0)
    for _ in range(20):
        x = rng.integers(0, 6, size=rng.integers(1, 15)).tolist()
        y = rng.integers(0, 6, size=rng.integers(1, 15)).tolist()
        assert cliffs_delta(x, y) == pytest.approx(_naive_delta(x, y))
    assert cliffs_delta([4, 5], [1, 2]) == 1.0
    assert cliffs_delta([1, 2, 3], [1, 2, 3]) == 0.0
    assert [cliffs_magnitude(d) for d in (0.1, -0.2, 0.4, -0.9)] == ["negligible", "small", "medium", "large"]


def test_pareto_front_and_dominance() -> None:
    pts = {"a": (1.0, 5.0), "b": (2.0, 2.0), "c": (3.0, 3.0), "d": (1.0, 5.0)}
    assert dominates(pts["b"], pts["c"]) and not dominates(pts["a"], pts["d"])
    assert pareto_front(pts) == {"a", "b", "d"}  # ties are not dominated


def _blocks(values: dict[str, list[float]], kpi: str = "ev_duration_s") -> pd.DataFrame:
    rows = []
    for ctrl, vals in values.items():
        for i, v in enumerate(vals):
            rows.append({"testbed": "testbed_a" if i % 2 else "testbed_b", "scenario": "s1",
                         "saturation": "vc_105", "seed": 1001 + i, "controller": ctrl, "kpi": kpi,
                         "value": float(v), "status": "ok"})
    return pd.DataFrame(rows)


def test_friedman_detects_consistent_ordering_and_skips_constant_blocks() -> None:
    n = 20
    df = _blocks({"GW_RTOS": [100 + i for i in range(n)], "B1_FT": [130 + i for i in range(n)],
                  "B3_FullEVP": [115 + i for i in range(n)]})
    r = friedman(df, "ev_duration_s", CTRLS)
    assert r["n_blocks"] == n and r["p"] < 1e-6 and r["kendall_w"] == pytest.approx(1.0)
    assert r["mean_rank__GW_RTOS"] == 1.0 and r["mean_rank__B1_FT"] == 3.0
    flat = _blocks({c: [5.0] * n for c in CTRLS})
    assert np.isnan(friedman(flat, "ev_duration_s", CTRLS)["p"])


def test_pairwise_signs_holm_and_identical_ablation() -> None:
    n = 24
    gw = [100.0 + (i % 5) for i in range(n)]
    df = _blocks({"GW_RTOS": gw, "B1_FT": [v + 30 for v in gw], "B3_FullEVP": [v - 10 for v in gw],
                  "A2_NoSpillback": list(gw)})
    pw = pairwise_table(df, ["ev_duration_s"], strata(df, ("overall",)), ["B1_FT", "B3_FullEVP", "A2_NoSpillback"])
    by = pw.set_index("comparator")
    assert by.loc["B1_FT", "gw_better_delta"] and by.loc["B1_FT", "cliffs_delta"] > 0.9
    assert by.loc["B1_FT", "pct_change_vs_comparator"] > 0 and by.loc["B1_FT", "significant_holm"]
    assert not by.loc["B3_FullEVP", "gw_better_delta"] and by.loc["B3_FullEVP", "mean_diff"] == pytest.approx(-10.0)
    a2 = by.loc["A2_NoSpillback"]
    assert a2["n_nonzero_diff"] == 0 and a2["p_wilcoxon"] == 1.0 and a2["cliffs_delta"] == 0.0
    assert not a2["significant_holm"]
    assert (pw["p_wilcoxon_holm"] >= pw["p_wilcoxon"]).all()


def test_t_settle_excludes_b1_by_construction() -> None:
    df = pd.concat([_blocks({"B1_FT": [0.0] * 3, "GW_RTOS": [5.0] * 3}, kpi="t_settle_paired_s"),
                    _blocks({"B1_FT": [1.0] * 3}, kpi="ev_duration_s")])
    kept = apply_kpi_exclusions(df)
    assert not ((kept["kpi"] == "t_settle_paired_s") & (kept["controller"] == "B1_FT")).any()
    assert ((kept["kpi"] == "ev_duration_s") & (kept["controller"] == "B1_FT")).sum() == 3


def test_integrity_parse_errors_log(tmp_path) -> None:  # type: ignore[no-untyped-def]
    from src.analysis.integrity import parse_errors_log

    log = tmp_path / "x.errors.log"
    log.write_text(
        "Warning: Teleporting vehicle 'veh_1'; waited too long (yield), lane='e_0', time=900.00.\n"
        "Warning: Teleporting vehicle 'ev_t1_0'; waited too long (jam), lane='e_1', time=950.00.\n"
        "Warning: Vehicle 'ev_t1_0' collision with person 'ped_3', lane=':J3_1_0', time=1238.00, stage=move.\n"
        "Warning: Person 'ped_9' is jammed on edge ':J2_c3', time=1393.00.\n", encoding="utf-8")
    out = parse_errors_log(log)
    assert dict(out["teleport_reasons"]) == {"waited too long (yield)": 1, "waited too long (jam)": 1}
    assert out["ev_teleports"] == 1
    assert out["collision_events"] == [{"collider": "ev_t1_0", "victim_kind": "person", "victim": "ped_3",
                                        "lane": ":J3_1_0", "time": 1238.0}]
    assert parse_errors_log(tmp_path / "missing.log")["log_missing"] is True


def _run_rows(ctrl: str, seed: int, kpis: dict[str, float], ev_profile: str = "conflict_multiev",
              testbed: str = "testbed_a") -> list[dict]:
    return [{"testbed": testbed, "scenario": f"vc_105_{ev_profile}_ped_los_e", "saturation": "vc_105",
             "ev_profile": ev_profile, "ped_regime": "ped_los_e", "controller": ctrl, "seed": seed,
             "kpi": k, "value": float(v), "status": "ok"} for k, v in kpis.items()]


def test_sla_flags_deadline_nfpa_and_unfinished_fail() -> None:
    from src.analysis.stats_pipeline import sla_flags

    rows = _run_rows("GW_RTOS", 1001, {"ev_duration_s": 120.0, "ev_time_loss_s": 20.0,
                                       "ev_duration_max_s": 250.0, "ev_unfinished": 0})
    rows += _run_rows("GW_RTOS", 1002, {"ev_duration_s": 100.0, "ev_time_loss_s": 5.0,
                                        "ev_duration_max_s": 100.0, "ev_unfinished": 1})
    f = pd.DataFrame(sla_flags(pd.DataFrame(rows))).set_index("seed")
    ok = f.loc[1001]
    assert ok["t_ff_s"] == 100.0 and ok["duration_over_tff"] == pytest.approx(1.2)
    assert not ok["deadline_k1.15"] and ok["deadline_k1.25"] and ok["deadline_k1.50"]
    assert ok["nfpa_240s_mean"] and not ok["nfpa_240s_all"] and ok["nfpa_480s_all"]
    bad = f.loc[1002]  # unfinished EV: censored duration fails every criterion
    crit = [c for c in f.columns if c.startswith(("deadline_", "nfpa_"))]
    assert not bad[crit].any()


def test_sla_mcnemar_counts_and_exact_p() -> None:
    from src.analysis.stats_pipeline import mcnemar_exact, sla_mcnemar, strata

    n = 20
    flags = []
    for i in range(n):
        base = {"testbed": "testbed_a", "scenario": "s", "saturation": "vc_105", "seed": 1001 + i}
        flags.append({**base, "controller": "GW_RTOS", **{c: i < 15 for c in ("deadline_k1.25",)}})
        flags.append({**base, "controller": "B1_FT", **{c: i < 5 for c in ("deadline_k1.25",)}})
    df = pd.DataFrame(flags)
    for c in ("deadline_k1.15", "deadline_k1.50", "nfpa_240s_mean", "nfpa_480s_mean", "nfpa_240s_all", "nfpa_480s_all"):
        df[c] = False
    r = sla_mcnemar(df, strata(df, ("overall",)), ["B1_FT"])
    row = r[r["criterion"] == "deadline_k1.25"].iloc[0]
    assert (row["gw_only_pass"], row["comp_only_pass"]) == (10, 0)
    assert row["rate_diff_gw_minus_comp"] == pytest.approx(0.5)
    assert row["p_mcnemar"] == pytest.approx(2 * 0.5 ** 10)
    assert mcnemar_exact(0, 0) == 1.0
    assert r[r["criterion"] == "nfpa_240s_mean"].iloc[0]["p_mcnemar"] == 1.0


def test_tier_gap_and_within_controller_contrast() -> None:
    from src.analysis.stats_pipeline import add_tier_gap_kpis, tier_contrast, strata

    rows = []
    for i in range(25):
        rows += _run_rows("GW_RTOS", 1001 + i, {"ev_tier1_waiting_s": 5.0, "ev_tier2_waiting_s": 20.0 + i,
                                                "ev_tier1_duration_s": 300.0, "ev_tier2_duration_s": 250.0})
        rows += _run_rows("B4_Greedy18s", 1001 + i, {"ev_tier1_waiting_s": 15.0 + (i % 3), "ev_tier2_waiting_s": 15.0 + (i % 3),
                                                     "ev_tier1_duration_s": 300.0, "ev_tier2_duration_s": 250.0})
    rows += _run_rows("GW_RTOS", 2001, {"ev_tier1_waiting_s": 3.0}, ev_profile="single_ev")  # no Tier-2: no gap
    df = pd.DataFrame(rows)
    gaps = add_tier_gap_kpis(df)
    assert set(gaps["kpi"]) == {"ev_tier_gap_wait_s", "ev_tier_gap_duration_s"}
    assert len(gaps) == 2 * 50 and (gaps[gaps["kpi"] == "ev_tier_gap_duration_s"]["value"] == -50.0).all()
    tc = tier_contrast(df, strata(df, ("overall",)), ["GW_RTOS", "B4_Greedy18s"]).set_index(["metric", "controller"])
    gw = tc.loc[("waiting", "GW_RTOS")]
    assert gw["n_runs"] == 25 and gw["tier1_prioritised"] and gw["cliffs_delta_t2_vs_t1"] == 1.0
    b4 = tc.loc[("waiting", "B4_Greedy18s")]
    assert b4["p_wilcoxon"] == 1.0 and not b4["tier1_prioritised"]
    assert not tc.loc[("duration", "GW_RTOS")]["tier1_prioritised"]  # route-length confound: Tier-2 shorter route
