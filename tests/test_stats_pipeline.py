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
